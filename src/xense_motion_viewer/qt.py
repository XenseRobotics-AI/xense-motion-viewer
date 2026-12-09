"""Interactive station selection for local robot simulations."""
import argparse
from pathlib import Path
import sys

from .adapters.elite import _load_qt_libraries, _qt_environment
from .stations import ELITE_MODELS, TIANJI_MODELS, add_station_arguments, discover_sim_stations


def _parser():
    parser = argparse.ArgumentParser(description='Offline station simulation with Qt input and Rerun output',
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    add_station_arguments(parser, tianji=True, model_alias=True)
    parser.add_argument('--recipe', type=Path)
    parser.add_argument('--collision-profile', help='auto, a profile JSON, or off; same semantics as elite-ik-sim')
    parser.add_argument('--instance-id', default='elite_station')
    parser.add_argument('--save', type=Path)
    parser.add_argument('--display-hz', type=int, choices=(30, 60), default=30,
                        help='Maximum display update frequency (default: 30 Hz)')
    parser.add_argument('--no-viewer', action='store_true')
    parser.add_argument('--no-show', action='store_true', help='Exercise public command/Qt callbacks and exit')
    parser.add_argument('--port', type=int, default=9876)
    parser.add_argument('--xyz-range', type=float, default=0.3)
    return parser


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
    for key, label in (ELITE_MODELS | TIANJI_MODELS | discover_sim_stations()).items():
        station.addItem(label, key)
    layout.addRow('机型', station)
    buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Open | QDialogButtonBox.StandardButton.Cancel)
    buttons.accepted.connect(dialog.accept)
    buttons.rejected.connect(dialog.reject)
    layout.addRow(buttons)
    return station.currentData() if dialog.exec() else None


def main(argv=None, *, pick=True):
    parser = _parser()
    args = parser.parse_args(argv)
    if not 0 < args.xyz_range < float('inf'):
        parser.error('--xyz-range must be finite and positive')
    app = _application()
    from PySide6.QtWidgets import QMessageBox
    model = args.station
    if model is None and pick and not (args.recipe or args.end_effector or args.no_show):
        model = choose_model()
        if model is None:
            return 0
    sim_models = discover_sim_stations()
    try:
        if model in sim_models:
            if args.end_effector or args.recipe or args.hardware_test_mode or args.assembly:
                raise ValueError(f'{model} 的末端和工位由 station.json 及其总装定义')
            args.collision_profile = args.collision_profile or 'auto'
            from .adapters.dual_arm_qt import run
            return run(app, model, args)
        if model not in TIANJI_MODELS:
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
        from .adapters.tianji_qt import run
        return run(app, model, args)
    except (ImportError, OSError, ValueError, RuntimeError, KeyError) as exc:
        if model == 'tianji-wuji' and args.collision_profile != 'off':
            message = f'Wuji 受保护仿真启动失败，运动未启用。{exc}'
        elif model in sim_models and args.collision_profile != 'off':
            message = f'{model} 受保护仿真启动失败，运动未启用。{exc}'
        else:
            message = f'{model} 仿真启动失败。{exc}'
        print(message, file=sys.stderr)
        if not args.no_show:
            QMessageBox.critical(None, '启动失败', message)
        return 1


if __name__ == '__main__':
    sys.exit(main())
