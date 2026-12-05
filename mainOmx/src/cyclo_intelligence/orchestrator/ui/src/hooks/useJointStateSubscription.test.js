import { renderHook, waitFor } from '@testing-library/react';
import ROSLIB from 'roslib';
import rosConnectionManager from '../utils/rosConnectionManager';
import useJointStateSubscription from './useJointStateSubscription';

jest.mock('react-redux', () => ({
  useSelector: (select) => select({ ros: { rosbridgeUrl: 'ws://test' } }),
}));
jest.mock('roslib', () => ({ Topic: jest.fn() }));
jest.mock('../utils/rosConnectionManager', () => ({ getConnection: jest.fn() }));

test.each([
  ['left.', [0, 1], [2, 3]],
  ['right.', [4, 5], [6, 7]],
])('renders %s preview values for the matching URDF joints', async (prefix, first, second) => {
  const subscribe = jest.fn();
  ROSLIB.Topic.mockImplementation(() => ({ subscribe, unsubscribe: jest.fn() }));
  rosConnectionManager.getConnection.mockResolvedValue({});
  const setJointValues = jest.fn();
  const setActionChunk = jest.fn();
  const options = { visualizationSource: 'action', enableActionPreview: true, previewJointPrefix: prefix };

  renderHook(() => useJointStateSubscription(setJointValues, setActionChunk, true, options));
  await waitFor(() => expect(subscribe).toHaveBeenCalledTimes(1));
  const receivePreview = subscribe.mock.calls[0][0];
  receivePreview({
    joint_names: ['left.joint1', 'left.gripper_joint_1', 'right.joint1', 'right.gripper_joint_1'],
    points: [{ positions: [0, 1, 4, 5] }, { positions: [2, 3, 6, 7] }],
  });

  const names = ['joint1', 'gripper_joint_1'];
  expect(setJointValues).toHaveBeenCalledWith({ name: names, position: first });
  expect(setActionChunk).toHaveBeenCalledWith({ names, points: [first, second] });
});
