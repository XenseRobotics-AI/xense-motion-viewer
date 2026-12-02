"""Interactive station selection for local robot simulations."""
import os
from pathlib import Path
import subprocess
import sys

from .adapters.elite import _load_qt_libraries, _parser, _qt_environment
from .adapters.tianji import MODELS


def _application():
    _load_qt_libraries(_qt_environment())
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def choose_model():
    from PySide6.QtWidgets import QComboBox, QDialog, QDialogButtonBox, QFormLayout
    dialog = QDialog()
    dialog.setWindowTitle('Xense Motion Viewer · 离线仿真')
    layout = QFormLayout(dialog)
    station = QComboBox()
    station.setObjectName('station')
    from libpyelite.assembly import available_models
    for model in sorted(available_models(), key=lambda m: m.id != 'diagonal-08-taccap'):
        station.addItem(model.label, model.id)
    for key, label in MODELS.items():
        station.addItem(label, key)
    layout.addRow('机型', station)
    buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Open | QDialogButtonBox.StandardButton.Cancel)
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addRow(buttons)
    return station.currentData() if dialog.exec() else None


def main(argv=None, *, pick=True):
    parser = _parser(qt=True)
    args = parser.parse_args(argv)
    if not 0 < args.xyz_range < float('inf'):
        parser.error('--xyz-range must be finite and positive')
    # Qt resolves plugins relative to the interpreter that owns the window.
    # Preserve the caller's overrides when switching to the separate SDK environment.
    caller_env = os.environ.copy()
    app = _application()
    from PySide6.QtWidgets import QMessageBox
    model = args.station
    if model is None and pick and not (args.recipe or args.end_effector or args.no_show):
        model = choose_model()
        if model is None:
            return 0
    try:
        if model not in MODELS:
            if args.assembly:
                raise ValueError('--assembly selects a Tianji assembly')
            from .adapters.elite import run_elite_qt
            args.station = None if model == 'elite' else model
            if pick and not args.recipe and args.collision_profile is None:
                args.collision_profile = 'auto'
            return run_elite_qt(args)
        if args.end_effector or args.recipe or args.hardware_test_mode:
            raise ValueError('天机的末端和工位由所选机型及其总装定义')
        args.collision_profile = args.collision_profile or 'auto'
        options = ['--port', str(args.port), '--collision-profile', args.collision_profile,
                   '--xyz-range', str(args.xyz_range), '--display-hz', str(args.display_hz)]
        if args.no_viewer:
            options.append('--no-viewer')
        if args.no_show:
            options.append('--no-show')
        if args.save:
            options.extend(['--save', str(args.save)])
        installed = Path(sys.prefix) / 'tianji' / 'bin' / 'python'
        python = args.tianji_python or (installed if installed.is_file() else None)
        if python is not None and python.absolute() != Path(sys.executable).absolute():
            # RoboGuard's two SDK integrations currently pin different versions.
            # Keep each native library and its Qt/Rerun dependencies in one process.
            python = python.absolute()
            options.extend(['--model', model])
            if args.assembly:
                options.extend(['--assembly', str(args.assembly)])
            env = dict(caller_env, PATH=os.pathsep.join((str(python.parent), caller_env.get('PATH', ''))))
            # Keep the working picker available to explain missing basic imports
            # or Qt platform plugins before replacing it with the other interpreter.
            try:
                bootstrap = subprocess.run(
                    [str(python), '-c', 'from xense_motion_viewer.qt import _parser, _application; '
                     '_parser(qt=True); _application()'],
                    env=env, capture_output=True, text=True, errors='replace', timeout=15,
                )
            except subprocess.TimeoutExpired as exc:
                raise RuntimeError(f'天机环境 {python} 的 Qt 初始化超时') from exc
            if bootstrap.returncode:
                detail = bootstrap.stderr.strip() or f'退出码 {bootstrap.returncode}'
                if 'Traceback (most recent call last)' in detail:
                    detail = detail.splitlines()[-1]
                raise RuntimeError(f'天机环境 {python} 无法启动选定机型。\n{detail[-700:]}')
            os.execve(python, [str(python), '-m', 'xense_motion_viewer.qt', *options], env)
        from .adapters.tianji_qt import run
        return run(app, model, args)
    except (ImportError, OSError, ValueError, RuntimeError, KeyError) as exc:
        if model == 'tianji-wuji' and args.collision_profile != 'off':
            message = f'Wuji 受保护仿真启动失败，运动未启用。{exc}'
        else:
            message = f'{model} 仿真启动失败。{exc}'
        print(message, file=sys.stderr)
        QMessageBox.critical(None, '启动失败', message)
        return 1


if __name__ == '__main__':
    sys.exit(main())
