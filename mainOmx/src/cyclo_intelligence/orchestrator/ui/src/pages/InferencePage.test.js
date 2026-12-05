import { configureStore } from '@reduxjs/toolkit';
import { render, screen, within } from '@testing-library/react';
import { Provider } from 'react-redux';
import InferencePage from './InferencePage';
import taskReducer from '../features/tasks/taskSlice';
import uiReducer from '../features/ui/uiSlice';
import { useRosServiceCaller } from '../hooks/useRosServiceCaller';

jest.mock('react-hot-toast', () => ({ useToasterStore: () => ({ toasts: [] }) }));
jest.mock('../hooks/useRosServiceCaller');
jest.mock('../components/InferenceControlPanel', () => () => null);
jest.mock('../components/InferencePanel', () => () => null);
jest.mock('../components/HeartbeatStatus', () => () => null);
jest.mock('../components/InlineSystemStatus', () => () => null);
jest.mock('../components/ImageGrid', () => () => null);
jest.mock('../components/RecordTopicMonitor', () => () => null);
jest.mock('../components/RobotViewer3D', () => ({ stateJointTopicsOverride }) => (
  <div>{stateJointTopicsOverride?.[0] ?? 'Single arm viewer'}</div>
));

function renderPage(robotType) {
  const initialTasks = taskReducer(undefined, { type: '@@INIT' });
  const store = configureStore({
    reducer: { tasks: taskReducer, ui: uiReducer },
    preloadedState: { tasks: { ...initialTasks, robotType } },
  });
  render(<Provider store={store}><InferencePage /></Provider>);
}

test('shows two OMX followers with separate state topics in the Inference tab', async () => {
  const left = '/omx/left/follower/joint_states';
  const right = '/omx/right/follower/joint_states';
  useRosServiceCaller.mockReturnValue({
    sendRecordCommand: jest.fn().mockResolvedValue({ success: true }),
    getRobotInfo: jest.fn().mockResolvedValue({
      success: true,
      robot_type: 'omx_dual',
      urdf_path: 'urdf/omx_f.urdf',
      state_joint_topics: [left, right],
    }),
  });

  renderPage('omx_dual');

  expect(within(await screen.findByRole('region', { name: 'L Follower' })).getByText(left)).toBeInTheDocument();
  expect(within(screen.getByRole('region', { name: 'R Follower' })).getByText(right)).toBeInTheDocument();
  expect(screen.queryByText('Single arm viewer')).not.toBeInTheDocument();
});

test('keeps the existing single arm viewer for omx_f', () => {
  useRosServiceCaller.mockReturnValue({
    sendRecordCommand: jest.fn().mockResolvedValue({ success: true }),
  });

  renderPage('omx_f');

  expect(screen.getByText('Single arm viewer')).toBeInTheDocument();
  expect(screen.queryByRole('region', { name: 'L Follower' })).not.toBeInTheDocument();
});
