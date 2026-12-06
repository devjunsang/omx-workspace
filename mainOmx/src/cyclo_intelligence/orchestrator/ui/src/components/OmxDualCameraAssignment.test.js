import React from 'react';
import { render, screen, fireEvent, waitFor } from '@testing-library/react';
import OmxDualCameraAssignment, { assignmentProblem } from './OmxDualCameraAssignment';

const port = (p) => `/dev/v4l/by-path/pci-0000:00:14.0-usb-0:${p}:1.0-video-index0`;
const report = (assigned = [null, null, null, null]) => ({
  detected: [1, 2, 3, 4].map((p, i) => ({ path: port(p), model: 'Innomaker', port: String(p), assigned_as: assigned[i] })),
  ignored: ['HD Webcam: HD Webcam'],
  supported_models: ['Innomaker', 'SNAP U2'],
  assignment: {},
  missing: [],
  source: 'shared',
  cameras_running: false,
});
const ok = (body) => ({ ok: true, json: async () => body });

beforeEach(() => { global.fetch = jest.fn(); });
afterEach(() => { jest.resetAllMocks(); });

async function openAndDetect() {
  fireEvent.click(screen.getByRole('button', { name: /Camera assignment/ }));
  fireEvent.click(screen.getByRole('button', { name: 'Detect cameras' }));
  await screen.findByText('USB port 1');
}

test('assignmentProblem needs each number exactly once', () => {
  expect(assignmentProblem({ a: 'camera1', b: 'camera2', c: 'camera3' })).toMatch('camera4');
  expect(assignmentProblem({ a: 'camera1', b: 'camera1', c: 'camera3', d: 'camera4' })).toMatch('camera2');
  expect(assignmentProblem({ a: 'camera1', b: 'camera2', c: 'camera3', d: 'camera4', e: '' })).toBe('');
});

test('save posts camera number -> USB port only after all four are assigned', async () => {
  fetch.mockResolvedValue(ok(report()));
  render(<OmxDualCameraAssignment camerasRunning={false} disabled={false} />);
  await openAndDetect();

  const save = screen.getByRole('button', { name: 'Save assignment' });
  expect(save).toBeDisabled();
  expect(screen.getByText(/Ignored \(not a supported model\): HD Webcam/)).toBeInTheDocument();
  expect(screen.getAllByRole('combobox')).toHaveLength(4);
  ['camera3', 'camera1', 'camera4', 'camera2'].forEach((name, i) => {
    fireEvent.change(screen.getByLabelText(`Camera number for USB port ${i + 1}`), { target: { value: name } });
  });
  expect(save).toBeEnabled();
  fireEvent.click(save);

  await waitFor(() => expect(fetch.mock.calls.some(([, init]) => init?.method === 'POST')).toBe(true));
  const [, init] = fetch.mock.calls.find(([, call]) => call?.method === 'POST');
  expect(JSON.parse(init.body).cameras).toEqual({
    camera1: port(2), camera2: port(4), camera3: port(1), camera4: port(3),
  });
});

test('no previews or saving while cameras are running', async () => {
  fetch.mockResolvedValue(ok(report(['camera1', 'camera2', 'camera3', 'camera4'])));
  render(<OmxDualCameraAssignment camerasRunning disabled={false} />);
  await openAndDetect();

  expect(screen.queryByRole('img')).toBeNull();
  expect(screen.getByRole('button', { name: 'Save assignment' })).toBeDisabled();
  expect(screen.getByText(/Turn Cameras off/)).toBeInTheDocument();
});
