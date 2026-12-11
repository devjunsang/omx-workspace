"""Standalone local dataset inference in an existing LeRobot environment."""
import argparse
from contextlib import redirect_stdout
import json
import sys

from .policy import ActPolicy, offline
from .recordings import read_lerobot


def main():
    """Run an offline ACT check without MuJoCo, CUDA, or ROS dependencies on CPU."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('checkpoint')
    parser.add_argument('dataset')
    parser.add_argument('--episode', type=int, default=0)
    parser.add_argument('--frames', type=int, default=1)
    parser.add_argument('--device', default='cpu')
    args = parser.parse_args()
    episode, videos = read_lerobot(args.dataset, args.episode)
    with redirect_stdout(sys.stderr):
        policy = ActPolicy(args.checkpoint, args.device)
        result = offline(policy, episode.state.time - episode.begin, episode.state.values,
                         episode.action.values, videos, args.frames)
    result['episode'] = args.episode
    print(json.dumps(result, allow_nan=False))


if __name__ == '__main__':
    main()
