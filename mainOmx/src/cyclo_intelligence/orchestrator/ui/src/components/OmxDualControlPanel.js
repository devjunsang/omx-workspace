import React, { useCallback, useEffect, useState } from 'react';
import { useSelector } from 'react-redux';
import clsx from 'clsx';
import { InferencePhase } from '../constants/taskPhases';
import OmxDualCameraAssignment from './OmxDualCameraAssignment';

// Process control for OMX Dual (tools/omx_dual_teleop/omx.py via /api/omx-dual).
// Each hardware start asks the operator to confirm the same physical safety
// preparation that `--armed` stands for on the command line.

const POLL_MS = 3000;

const SAFETY_CHECKS = [
  'People and objects are clear of both arm workspaces.',
  'Both arms are fixed in place and ready to move.',
  'A physical stop (power cut or E-Stop) is within reach.',
];
const SUPPORT_CHECK =
  'The follower arms are supported: they may drop when their controllers turn off.';

const SIDES = [
  { side: 'left', label: 'Left (L)' },
  { side: 'right', label: 'Right (R)' },
];

const MODE_LABELS = {
  teleop: 'Teleop (Follower tracks Leader)',
  inference: 'Inference (Followers only)',
  mixed: 'Mixed: check each arm',
  off: 'All arms off',
};

async function api(path, body) {
  const response = await fetch(`/api/omx-dual${path}`, body === undefined
    ? { cache: 'no-store' }
    : { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
  let data = {};
  try {
    data = await response.json();
  } catch (_error) {
    data = {};
  }
  if (!response.ok) {
    const detail = data.detail;
    const failure = new Error(
      typeof detail === 'string' ? detail : detail?.message || `Request failed (${response.status})`
    );
    failure.steps = detail?.steps || [];
    failure.status = detail?.status;
    throw failure;
  }
  return data;
}

function ConfirmDialog({ request, onCancel, onConfirm }) {
  const [checked, setChecked] = useState({});
  const allChecked = request.checks.every((_item, index) => checked[index]);
  return (
    <div className="fixed inset-0 z-50 flex items-center justify-center bg-black/40">
      <div role="dialog" aria-modal="true" aria-label={request.title}
           className="w-[28rem] rounded-xl bg-white p-5 shadow-xl">
        <p className="text-lg font-bold">{request.title}</p>
        {request.note && <p className="mt-2 text-sm text-orange-800">{request.note}</p>}
        <div className="mt-3 flex flex-col gap-2">
          {request.checks.map((text, index) => (
            <label key={text} className="flex items-start gap-2 text-sm">
              <input type="checkbox" className="mt-1" checked={Boolean(checked[index])}
                     onChange={(event) => setChecked({ ...checked, [index]: event.target.checked })} />
              <span>{text}</span>
            </label>
          ))}
        </div>
        <p className="mt-3 text-xs text-gray-500">
          These buttons start and stop processes. They are not an emergency stop.
        </p>
        <div className="mt-4 flex justify-end gap-2">
          <button type="button" className="rounded-md border px-3 py-1.5" onClick={onCancel}>
            Cancel
          </button>
          <button type="button" disabled={!allChecked} onClick={onConfirm}
                  className="rounded-md bg-orange-600 px-3 py-1.5 font-semibold text-white disabled:opacity-40">
            Confirm
          </button>
        </div>
      </div>
    </div>
  );
}

function StateDot({ on, label }) {
  return (
    <span className="flex items-center gap-1 text-sm" aria-label={`${label} ${on ? 'running' : 'stopped'}`}>
      <span className={clsx('inline-block h-2.5 w-2.5 rounded-full', on ? 'bg-green-500' : 'bg-gray-300')} />
      {label}
    </span>
  );
}

export default function OmxDualControlPanel() {
  const inferencePhase = useSelector((state) => state.tasks.inferenceStatus?.inferencePhase);
  const [status, setStatus] = useState(null);
  const [statusError, setStatusError] = useState('');
  const [busy, setBusy] = useState(false);
  const [pending, setPending] = useState(null);
  const [result, setResult] = useState(null);

  const refresh = useCallback(async () => {
    try {
      setStatus(await api('/status'));
      setStatusError('');
    } catch (failure) {
      setStatusError(failure.message);
    }
  }, []);

  useEffect(() => {
    refresh();
    const timer = setInterval(refresh, POLL_MS);
    return () => clearInterval(timer);
  }, [refresh]);

  const units = status?.units || {};
  const teleopRunning = Boolean(units.left || units.right);
  const inferenceRunning = inferencePhase === InferencePhase.INFERENCING;

  const run = useCallback(async (label, path, body) => {
    setPending(null);
    setBusy(true);
    try {
      const data = await api(path, body);
      setResult({ ok: true, label, steps: data.steps || [], message: 'Done' });
      if (data.status) setStatus(data.status);
    } catch (failure) {
      setResult({ ok: false, label, steps: failure.steps || [], message: failure.message });
      if (failure.status) setStatus(failure.status);
      else refresh();
    } finally {
      setBusy(false);
    }
  }, [refresh]);

  const ask = (title, checks, action, note) => setPending({ title, checks, action, note });

  const startTeleopAll = () => ask(
    'Start demonstration (teleop) for both arms',
    SAFETY_CHECKS,
    () => run('Demonstration start', '/sequences/teleop', { armed: true }),
  );
  const startInferenceAll = () => ask(
    'Start inference mode (followers only)',
    teleopRunning ? [...SAFETY_CHECKS, SUPPORT_CHECK] : SAFETY_CHECKS,
    () => run('Inference start', '/sequences/inference', { armed: true, stop_teleop: teleopRunning }),
    teleopRunning ? 'Teleop is running. It will be stopped first so the followers stop tracking the leaders.' : '',
  );
  const stopAll = () => ask(
    'Stop all arms and cameras',
    [SUPPORT_CHECK],
    () => run('Stop all', '/sequences/stop-all', {}),
    'The shared Zenoh router keeps running.',
  );
  const startUnit = (unit, title) => ask(
    title, SAFETY_CHECKS, () => run(title, `/units/${unit}/start`, { armed: true }),
  );
  const stopUnit = (unit, title) => ask(
    title, [SUPPORT_CHECK], () => run(title, `/units/${unit}/stop`, {}),
  );

  const button = (label, onClick, tone = 'gray', disabled = false) => (
    <button type="button" onClick={onClick} disabled={busy || !status || disabled}
            className={clsx(
              'rounded-md px-3 py-1.5 text-sm font-semibold shadow-sm disabled:opacity-40',
              tone === 'blue' && 'bg-blue-600 text-white',
              tone === 'orange' && 'bg-orange-600 text-white',
              tone === 'red' && 'bg-red-600 text-white',
              tone === 'gray' && 'border bg-white text-gray-800',
            )}>
      {label}
    </button>
  );

  return (
    <section aria-label="OMX Dual control" className="w-full max-w-3xl rounded-xl bg-gray-100 p-4 shadow-md">
      <div className="flex items-center justify-between">
        <p className="text-lg font-bold">OMX Dual Control</p>
        <span className="text-sm font-semibold">
          {status ? MODE_LABELS[status.mode] : 'Checking...'}
          {status && !status.router && ' · Zenoh router off'}
        </span>
      </div>
      {statusError && <p className="mt-2 text-sm text-red-700">Status unavailable: {statusError}</p>}
      {inferenceRunning && (
        <p className="mt-2 rounded-md bg-orange-50 p-2 text-sm font-semibold text-orange-800">
          Inference is running. Stop it in the Inference tab before switching or stopping arms.
        </p>
      )}

      <div className="mt-3 flex flex-wrap gap-2">
        {button('Start demonstration (teleop)', startTeleopAll, 'blue')}
        {button('Start inference (followers only)', startInferenceAll, 'orange')}
        {button('Stop all', stopAll, 'red')}
      </div>

      <div className="mt-4 grid grid-cols-3 gap-3">
        {SIDES.map(({ side, label }) => (
          <div key={side} className="rounded-lg bg-white p-3">
            <p className="font-semibold">{label}</p>
            <StateDot on={Boolean(units[side])} label="Leader → Follower" />
            <StateDot on={Boolean(units[`${side}-follower`])} label="Follower only" />
            <div className="mt-2 flex flex-col gap-1.5">
              {units[side]
                ? button('Disconnect Leader', () => stopUnit(side, `Disconnect ${label} leader and follower`))
                : button('Connect Leader', () => startUnit(side, `Connect ${label} leader and follower`))}
              {units[`${side}-follower`]
                ? button('Stop Follower', () => stopUnit(`${side}-follower`, `Stop ${label} follower`))
                : button('Start Follower only', () => startUnit(`${side}-follower`, `Start ${label} follower only`))}
            </div>
          </div>
        ))}
        <div className="rounded-lg bg-white p-3">
          <p className="font-semibold">Cameras</p>
          <StateDot on={Boolean(units.cameras)} label="4 cameras" />
          <div className="mt-2 flex flex-col gap-1.5">
            {units.cameras
              ? button('Cameras off', () => run('Cameras off', '/units/cameras/stop', {}))
              : button('Cameras on', () => run('Cameras on', '/units/cameras/start', {}))}
          </div>
        </div>
      </div>

      <OmxDualCameraAssignment camerasRunning={Boolean(units.cameras)} disabled={busy || !status} />

      {busy && <p className="mt-3 text-sm text-gray-600">Running... this can take up to a minute.</p>}
      {result && !busy && (
        <div className={clsx('mt-3 rounded-md p-2 text-sm', result.ok ? 'bg-green-50' : 'bg-red-50 text-red-800')}>
          <p className="font-semibold">{result.label}: {result.message}</p>
          {result.steps.length > 0 && (
            <ul className="mt-1 list-disc pl-5">
              {result.steps.map((step) => <li key={step.step}>{step.step}</li>)}
            </ul>
          )}
        </div>
      )}

      {pending && (
        <ConfirmDialog request={pending} onCancel={() => setPending(null)} onConfirm={pending.action} />
      )}
    </section>
  );
}
