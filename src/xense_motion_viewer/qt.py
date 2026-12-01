"""Interactive station selection for local robot simulations."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

from .adapters.elite import _load_qt_libraries, _qt_environment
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
    station.addItem('Elite CS66', 'elite')
    for key, label in MODELS.items():
        station.addItem(label, key)
    layout.addRow('机型', station)
    buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Open | QDialogButtonBox.StandardButton.Cancel)
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addRow(buttons)
    return station.currentData() if dialog.exec() else None


def main(argv=None):
    parser = argparse.ArgumentParser(description='Xense offline simulation workbench')
    parser.add_argument('--model', choices=['elite', *MODELS], help='Skip the station picker')
    parser.add_argument('--tianji-python', type=Path, help='Python in a separate Tianji SDK environment')
    parser.add_argument('--assembly', type=Path, help='Tianji assembly directory in xense-description')
    parser.add_argument('--collision-profile', default='auto', help='auto, off or profile JSON')
    parser.add_argument('--no-viewer', action='store_true', help='Run Qt without opening the Rerun window')
    parser.add_argument('--save', type=Path, help='Record Rerun data to this .rrd')
    parser.add_argument('--port', type=int, default=9876)
    args = parser.parse_args(argv)
    # Qt resolves plugins relative to the interpreter that owns the window.
    # Preserve the caller's overrides when switching to the separate SDK environment.
    caller_env = os.environ.copy()
    app = _application()
    from PySide6.QtWidgets import QMessageBox
    model = args.model or choose_model()
    if model is None:
        return 0
    try:
        options = ['--port', str(args.port), '--collision-profile', args.collision_profile]
        if args.no_viewer:
            options.append('--no-viewer')
        if args.save:
            options.extend(['--save', str(args.save)])
        if model == 'elite':
            if args.assembly:
                raise ValueError('--assembly selects a Tianji assembly')
            from .adapters.elite import qt_main
            return qt_main(options)
        if args.tianji_python is not None:
            # RoboGuard's two SDK integrations currently pin different versions.
            # Keep each native library and its Qt/Rerun dependencies in one process.
            python = args.tianji_python.absolute()
            options.extend(['--model', model])
            if args.assembly:
                options.extend(['--assembly', str(args.assembly)])
            env = dict(caller_env, PATH=os.pathsep.join((str(python.parent), caller_env.get('PATH', ''))))
            # Keep the working picker available to explain missing basic imports
            # or Qt platform plugins before replacing it with the other interpreter.
            try:
                bootstrap = subprocess.run(
                    [str(python), '-c', 'from xense_motion_viewer.qt import _application; _application()'],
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
