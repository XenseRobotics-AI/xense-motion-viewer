"""Station selection shared by the offline input frontends."""
import json
from pathlib import Path

STATION_ASSETS = Path(__file__).parent / 'assets' / 'stations'
ELITE_MODELS = {'elite-taccap': 'Elite CS66 · TacCap', 'elite-dh-ag95': 'Elite CS66 · DH AG95'}
TIANJI_MODELS = {
    'tianji-wuji': 'Tianji M6-40 · Wuji Hand 2',
    'tianji-taccap': 'Tianji M6-40 · TacCap',
    'tianji-bare': 'Tianji M6-40 · Bare flange',
}


def discover_sim_stations(assets_root=None):
    """Discover config-driven Qt-only dual-arm stations from ``*/station.json``."""
    root = STATION_ASSETS if assets_root is None else Path(assets_root)
    if not root.is_dir():
        return {}
    entries = []
    for manifest in sorted(root.glob('*/station.json')):
        data = json.loads(manifest.read_text(encoding='utf-8'))
        if data.get('schema') != 1:
            raise ValueError(f'Unsupported station manifest schema in {manifest}')
        station_id = data.get('id')
        label = data.get('label')
        if station_id != manifest.parent.name or not isinstance(label, str) or not label:
            raise ValueError(f'Invalid station id/label in {manifest}')
        if station_id in ELITE_MODELS or station_id in TIANJI_MODELS:
            raise ValueError(f'Station id {station_id!r} conflicts with a built-in station')
        order = int(data.get('order', 100))
        entries.append((order, station_id, label))
    entries.sort(key=lambda item: (item[0], item[1]))
    return {station_id: label for _, station_id, label in entries}


def add_station_arguments(parser, *, tianji=False, model_alias=False, sim_stations=None):
    models = dict(ELITE_MODELS)
    if tianji:
        models.update(TIANJI_MODELS)
        parser.add_argument('--assembly', type=Path, help='Tianji assembly directory')
    if tianji if sim_stations is None else sim_stations:
        models.update(discover_sim_stations())
    if model_alias:
        parser.add_argument('--model', dest='station', choices=sorted(set(models) | {'elite'}), help='Alias for --station')
    parser.add_argument('--station', choices=sorted(models), help='Offline robot station')
    parser.add_argument('--end-effector', choices=[key.removeprefix('elite-') for key in ELITE_MODELS],
                        help='Elite station end effector')
    parser.add_argument('--hardware-test-mode', action='store_true',
                        help='Enable RoboGuard virtual test plates in the offline Elite station')
    labels = '\n'.join(f'{key}: {label}' for key, label in models.items())
    parser.add_argument('--list-models', action='version', version=labels, help='List station models and exit')
