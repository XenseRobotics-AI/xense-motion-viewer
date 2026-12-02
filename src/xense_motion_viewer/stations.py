"""Station selection shared by the offline input frontends."""
from pathlib import Path

STATION_ASSETS = Path(__file__).parent / 'assets' / 'stations'
ELITE_MODELS = {'elite-taccap': 'Elite CS66 · TacCap', 'elite-dh-ag95': 'Elite CS66 · DH AG95'}
TIANJI_MODELS = {
    'tianji-wuji': 'Tianji M6-40 · Wuji Hand 2',
    'tianji-taccap': 'Tianji M6-40 · TacCap',
    'tianji-bare': 'Tianji M6-40 · Bare flange',
}


def add_station_arguments(parser, *, tianji=False, model_alias=False):
    models = dict(ELITE_MODELS)
    if tianji:
        models.update(TIANJI_MODELS)
        parser.add_argument('--assembly', type=Path, help='Tianji assembly directory')
    if model_alias:
        parser.add_argument('--model', dest='station', choices=sorted(set(models) | {'elite'}), help='Alias for --station')
    parser.add_argument('--station', choices=sorted(models), help='Offline robot station')
    parser.add_argument('--end-effector', choices=[key.removeprefix('elite-') for key in ELITE_MODELS],
                        help='Elite station end effector')
    parser.add_argument('--hardware-test-mode', action='store_true',
                        help='Enable RoboGuard virtual test plates in the offline Elite station')
    labels = '\n'.join(f'{key}: {label}' for key, label in models.items())
    parser.add_argument('--list-models', action='version', version=labels, help='List station models and exit')
