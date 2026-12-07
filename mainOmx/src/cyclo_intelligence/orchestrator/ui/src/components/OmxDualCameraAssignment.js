import React, { useCallback, useState } from 'react';
import clsx from 'clsx';

// Detect the connected USB cameras, preview each one and choose which is
// camera1..camera4 on this PC (saved to devices.local.json by omx.py).
// The cameras have no unique serial, so a number is tied to a USB port.

const NAMES = ['camera1', 'camera2', 'camera3', 'camera4'];

async function request(path, body) {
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
    throw new Error(typeof detail === 'string' ? detail : detail?.message || `Request failed (${response.status})`);
  }
  return data;
}

export function assignmentProblem(draft) {
  const chosen = Object.values(draft).filter(Boolean);
  const missing = NAMES.filter((name) => !chosen.includes(name));
  if (missing.length) return `Not assigned yet: ${missing.join(', ')}`;
  if (chosen.length !== new Set(chosen).size) return 'Each camera number can be used only once';
  return '';
}

export default function OmxDualCameraAssignment({ camerasRunning, disabled }) {
  const [open, setOpen] = useState(false);
  const [report, setReport] = useState(null);
  const [draft, setDraft] = useState({});
  const [stamp, setStamp] = useState(0);
  const [loading, setLoading] = useState(false);
  const [message, setMessage] = useState(null);

  const detect = useCallback(async () => {
    setLoading(true);
    setMessage(null);
    try {
      const data = await request('/cameras');
      setReport(data);
      setDraft(Object.fromEntries(data.detected.map((camera) => [camera.path, camera.assigned_as || ''])));
      setStamp(Date.now());
    } catch (failure) {
      setMessage({ ok: false, text: failure.message });
    } finally {
      setLoading(false);
    }
  }, []);

  const save = async () => {
    setLoading(true);
    setMessage(null);
    try {
      const cameras = Object.fromEntries(
        Object.entries(draft).filter(([, name]) => name).map(([path, name]) => [name, path])
      );
      await request('/cameras/assignment', { cameras });
      setMessage({ ok: true, text: 'Camera assignment saved for this PC.' });
    } catch (failure) {
      setMessage({ ok: false, text: failure.message });
    } finally {
      setLoading(false);
    }
    detect();
  };

  const problem = assignmentProblem(draft);
  const locked = disabled || loading;

  return (
    <div className="mt-4 rounded-lg bg-white p-3">
      <button type="button" className="font-semibold" onClick={() => setOpen(!open)} aria-expanded={open}>
        {open ? '▾' : '▸'} Camera assignment (this PC)
      </button>
      {open && (
        <div className="mt-2 flex flex-col gap-2 text-sm">
          <p className="text-gray-700">
            camera1–camera4 must show the same views as when the training data was recorded.
            Check the previews before recording or inference. Two cameras of the same model swapped
            between their ports cannot be detected automatically.
          </p>
          {camerasRunning && (
            <p className="rounded-md bg-orange-50 p-2 text-orange-800">
              Turn Cameras off to preview and change the assignment.
            </p>
          )}
          <div>
            <button type="button" onClick={detect} disabled={locked}
                    className="rounded-md border bg-white px-3 py-1.5 font-semibold shadow-sm disabled:opacity-40">
              {report ? 'Detect again' : 'Detect cameras'}
            </button>
          </div>

          {report && (
            <>
              <p className="text-gray-600">
                Using the {report.source === 'local' ? 'saved assignment for this PC' : 'shared default from devices.json'}.
                {' '}{report.detected.length} supported camera(s) connected
                {report.supported_models?.length > 0 && ` (${report.supported_models.join(', ')})`}.
              </p>
              {report.ignored?.length > 0 && (
                <p className="text-gray-500">Ignored (not a supported model): {report.ignored.join(', ')}</p>
              )}
              {report.missing.length > 0 && (
                <p className="text-red-700">
                  No camera on the port of: {report.missing.join(', ')}. Assign the connected cameras below.
                </p>
              )}
              <div className="grid grid-cols-2 gap-3">
                {report.detected.map((camera) => (
                  <div key={camera.path} className="rounded-md border p-2">
                    {camerasRunning ? (
                      <div className="flex h-36 items-center justify-center bg-gray-100 text-gray-500">Preview off</div>
                    ) : (
                      <img alt={`Preview of ${camera.model} on USB port ${camera.port}`}
                           className="h-36 w-full bg-gray-100 object-contain"
                           src={`/api/omx-dual/cameras/snapshot?path=${encodeURIComponent(camera.path)}&t=${stamp}`} />
                    )}
                    <p className="mt-1 font-semibold">{camera.model}</p>
                    <p className="text-gray-600">USB port {camera.port}</p>
                    <select aria-label={`Camera number for USB port ${camera.port}`}
                            className="mt-1 w-full rounded border p-1"
                            value={draft[camera.path] || ''} disabled={locked || camerasRunning}
                            onChange={(event) => setDraft({ ...draft, [camera.path]: event.target.value })}>
                      <option value="">Not used</option>
                      {NAMES.map((name) => <option key={name} value={name}>{name}</option>)}
                    </select>
                  </div>
                ))}
              </div>
              {problem && <p className="text-gray-700">{problem}</p>}
              <div>
                <button type="button" onClick={save} disabled={locked || camerasRunning || Boolean(problem)}
                        className="rounded-md bg-blue-600 px-3 py-1.5 font-semibold text-white shadow-sm disabled:opacity-40">
                  Save assignment
                </button>
              </div>
            </>
          )}
          {loading && <p className="text-gray-600">Working...</p>}
          {message && (
            <p className={clsx('rounded-md p-2', message.ok ? 'bg-green-50' : 'bg-red-50 text-red-800')}>{message.text}</p>
          )}
        </div>
      )}
    </div>
  );
}
