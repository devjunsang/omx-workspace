import { selectReplayArm } from './Viewer3DPanel';

jest.mock('../RobotViewer3D', () => () => null);

test('replay separates left and right columns and preserves each frame and real zeros', () => {
  const data = {
    timestamps: [0, 1],
    names: ['left.joint1', 'right.joint1', 'left.joint2', 'right.joint2'],
    positions: [1, 10, 2, 20, 0, 30, 4, 40],
  };
  expect(selectReplayArm(data, 'left')).toEqual({
    timestamps: [0, 1], names: ['joint1', 'joint2'], positions: [1, 2, 0, 4],
  });
  expect(selectReplayArm(data, 'right')).toEqual({
    timestamps: [0, 1], names: ['joint1', 'joint2'], positions: [10, 20, 30, 40],
  });
});
