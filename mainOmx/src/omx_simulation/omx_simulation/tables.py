"""Small local PyArrow entry point, usable independently of MuJoCo and ROS."""
import json
from pathlib import Path
import sys


def read(kind, source, index):
    """Read an episode or a camera timestamp sidecar without modifying it."""
    import pyarrow.parquet as pq
    import pyarrow.dataset as ds

    path = Path(source)
    if kind == 'camera':
        columns = ['frame_index', 'header_stamp_ns', 'recv_ns']
        return pq.read_table(path, columns=columns).to_pydict()
    if kind != 'episode':
        raise ValueError(f'Unknown table kind: {kind}')
    episodes = ds.dataset(path / 'meta/episodes', format='parquet')
    rows = episodes.to_table(filter=ds.field('episode_index') == index).to_pylist()
    if len(rows) != 1:
        raise ValueError(f'Expected one local episode with index {index}')
    row = rows[0]
    info = json.loads((path / 'meta/info.json').read_text())
    data = path / info['data_path'].format(
        chunk_index=row['data/chunk_index'], file_index=row['data/file_index'])
    table = ds.dataset(data, format='parquet').to_table(
        columns=['frame_index', 'timestamp', 'observation.state', 'action'],
        filter=ds.field('episode_index') == index).sort_by('frame_index')
    result = table.to_pydict()
    if result['frame_index'] != list(range(row['length'])):
        raise ValueError('Episode frame index is incomplete or duplicated')
    result['videos'] = {}
    for key, feature in info['features'].items():
        if feature['dtype'] != 'video':
            continue
        prefix = f'videos/{key}'
        result['videos'][key] = {
            'path': str(path / info['video_path'].format(
                video_key=key, chunk_index=row[f'{prefix}/chunk_index'],
                file_index=row[f'{prefix}/file_index'])),
            'from_timestamp': row[f'{prefix}/from_timestamp'],
            'to_timestamp': row[f'{prefix}/to_timestamp'],
        }
    return result


if __name__ == '__main__':
    print(json.dumps(read(sys.argv[1], sys.argv[2], int(sys.argv[3]))))
