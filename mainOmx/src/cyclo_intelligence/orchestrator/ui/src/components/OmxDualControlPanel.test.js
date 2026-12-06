import React from 'react';
import { render, screen, fireEvent, waitFor, within } from '@testing-library/react';
import OmxDualControlPanel from './OmxDualControlPanel';
import { InferencePhase } from '../constants/taskPhases';

let mockState;
jest.mock('react-redux', () => ({ useSelector: (fn) => fn(mockState) }));

const units = (overrides = {}) => ({
  left: false, right: false, 'left-follower': false, 'right-follower': false, cameras: false, ...overrides,
});
const statusBody = (overrides, mode = 'off') => ({ units: units(overrides), router: true, mode, busy: false });
const ok = (body) => ({ ok: true, json: async () => body });

beforeEach(() => {
  mockState = { tasks: { inferenceStatus: { inferencePhase: InferencePhase.READY } } };
  global.fetch = jest.fn();
});
afterEach(() => { jest.resetAllMocks(); });

function postCalls() {
  return fetch.mock.calls.filter(([, init]) => init?.method === 'POST');
}

async function confirmAll() {
  const dialog = screen.getByRole('dialog');
  const confirm = within(dialog).getByRole('button', { name: 'Confirm' });
  expect(confirm).toBeDisabled();
  within(dialog).getAllByRole('checkbox').forEach((box) => fireEvent.click(box));
  expect(confirm).toBeEnabled();
  fireEvent.click(confirm);
}

test('hardware start posts nothing until every safety check is confirmed', async () => {
  fetch.mockResolvedValue(ok(statusBody({})));
  render(<OmxDualControlPanel />);
  await screen.findByText('All arms off');

  fireEvent.click(screen.getByRole('button', { name: 'Start demonstration (teleop)' }));
  fireEvent.click(within(screen.getByRole('dialog')).getByRole('button', { name: 'Cancel' }));
  expect(postCalls()).toHaveLength(0);

  fetch.mockResolvedValueOnce(ok({ steps: [{ step: 'start left' }], status: statusBody({ left: true }, 'teleop') }));
  fireEvent.click(screen.getByRole('button', { name: 'Start demonstration (teleop)' }));
  await confirmAll();
  await waitFor(() => expect(postCalls()).toHaveLength(1));
  const [url, init] = postCalls()[0];
  expect(url).toBe('/api/omx-dual/sequences/teleop');
  expect(JSON.parse(init.body)).toEqual({ armed: true });
});

test('inference start asks to support arms and stops teleop when it is running', async () => {
  fetch.mockResolvedValue(ok(statusBody({ left: true, right: true }, 'teleop')));
  render(<OmxDualControlPanel />);
  await screen.findByText('Teleop (Follower tracks Leader)');

  fireEvent.click(screen.getByRole('button', { name: 'Start inference (followers only)' }));
  const dialog = screen.getByRole('dialog');
  expect(within(dialog).getByText(/may drop when their controllers turn off/)).toBeInTheDocument();
  expect(within(dialog).getAllByRole('checkbox')).toHaveLength(4);
  await confirmAll();
  await waitFor(() => expect(postCalls()).toHaveLength(1));
  expect(postCalls()[0][0]).toBe('/api/omx-dual/sequences/inference');
  expect(JSON.parse(postCalls()[0][1].body)).toEqual({ armed: true, stop_teleop: true });
});

test('failed sequence shows the server message and completed steps', async () => {
  fetch.mockResolvedValueOnce(ok(statusBody({})));
  render(<OmxDualControlPanel />);
  await screen.findByText('All arms off');

  fetch.mockResolvedValueOnce({
    ok: false,
    status: 400,
    json: async () => ({ detail: {
      message: 'start right failed: PING role/health verification failed',
      steps: [{ step: 'start left' }],
      status: statusBody({ left: true }, 'teleop'),
    } }),
  });
  fireEvent.click(screen.getByRole('button', { name: 'Start demonstration (teleop)' }));
  await confirmAll();
  await screen.findByText(/PING role\/health verification failed/);
  expect(screen.getByText('start left')).toBeInTheDocument();
});

test('per-arm and camera buttons follow unit state', async () => {
  fetch.mockResolvedValue(ok(statusBody({ left: true, cameras: true }, 'teleop')));
  render(<OmxDualControlPanel />);
  await screen.findByRole('button', { name: 'Disconnect Leader' });
  expect(screen.getByRole('button', { name: 'Connect Leader' })).toBeInTheDocument();
  expect(screen.getAllByRole('button', { name: 'Start Follower only' })).toHaveLength(2);

  fireEvent.click(screen.getByRole('button', { name: 'Cameras off' }));
  await waitFor(() => expect(postCalls()).toHaveLength(1));
  expect(postCalls()[0][0]).toBe('/api/omx-dual/units/cameras/stop');
  await screen.findByText('Cameras off: Done');

  fireEvent.click(screen.getByRole('button', { name: 'Disconnect Leader' }));
  await confirmAll();
  await waitFor(() => expect(postCalls()).toHaveLength(2));
  expect(postCalls()[1][0]).toBe('/api/omx-dual/units/left/stop');
});

test('warns while inference is running', async () => {
  mockState.tasks.inferenceStatus.inferencePhase = InferencePhase.INFERENCING;
  fetch.mockResolvedValue(ok(statusBody({ 'left-follower': true, 'right-follower': true }, 'inference')));
  render(<OmxDualControlPanel />);
  expect(await screen.findByText(/Stop it in the Inference tab/)).toBeInTheDocument();
});
