import React, { useEffect, useRef, useState } from 'react';

const labels = {
  auto_exposure: 'Exposure mode',
  exposure_time_absolute: 'Exposure (0.1 ms)',
  white_balance_automatic: 'Automatic white balance',
  white_balance_temperature: 'White balance (K)',
  brightness: 'Brightness',
  contrast: 'Contrast',
  saturation: 'Saturation',
  gain: 'Gain',
  sharpness: 'Sharpness',
  gamma: 'Gamma',
  hue: 'Hue',
  exposure_dynamic_framerate: 'Allow automatic exposure to lower FPS',
};

const displayOrder = Object.keys(labels);

async function requestSettings(camera, method, values) {
  const request = method === 'PUT'
    ? { method, headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ values }) }
    : { method, cache: 'no-store' };
  const response = await fetch(`/api/camera-settings/${camera}`, request);
  const data = await response.json();
  if (!response.ok) {
    throw new Error(typeof data.detail === 'string' ? data.detail : 'Could not update the camera.');
  }
  return data;
}

export default function CameraSettingsDialog({ camera, onClose }) {
  const dialog = useRef(null);
  const [controls, setControls] = useState(null);
  const [values, setValues] = useState({});
  const [saved, setSaved] = useState(false);
  const [notice, setNotice] = useState('');
  const [error, setError] = useState('');
  const [busy, setBusy] = useState(false);

  const load = (data) => {
    setControls(data.controls);
    setValues(Object.fromEntries(Object.entries(data.controls).map(([key, item]) => [key, item.value])));
    setSaved(Object.keys(data.saved).length > 0);
  };

  useEffect(() => {
    dialog.current?.showModal();
    let active = true;
    requestSettings(camera, 'GET')
      .then((data) => { if (active) load(data); })
      .catch((failure) => { if (active) setError(failure.message); });
    return () => { active = false; };
  }, [camera]);

  const disabled = (key) => {
    if (key === 'exposure_time_absolute' && controls.auto_exposure) {
      return values.auto_exposure !== 1;
    }
    if (key === 'white_balance_temperature' && controls.white_balance_automatic) {
      return values.white_balance_automatic !== 0;
    }
    return controls[key].inactive;
  };

  const change = (key, value) => {
    setValues((previous) => ({ ...previous, [key]: value }));
    setNotice('');
  };

  const save = async (event) => {
    event.preventDefault();
    const changes = Object.fromEntries(Object.entries(values).filter(([key, value]) => (
      value !== controls[key].value && !disabled(key)
    )));
    setBusy(true);
    setError('');
    setNotice('');
    try {
      load(await requestSettings(camera, 'PUT', changes));
      setNotice('Applied and saved.');
    } catch (failure) {
      setError(failure.message);
    } finally {
      setBusy(false);
    }
  };

  return (
    <dialog ref={dialog} aria-labelledby="camera-settings-title"
      onCancel={(event) => { event.preventDefault(); if (!busy) onClose(); }}
      className="w-[min(32rem,92vw)] max-h-[85vh] rounded-xl p-0 text-slate-900 shadow-xl backdrop:bg-black/45">
      <form onSubmit={save} className="flex flex-col">
        <header className="flex items-center justify-between border-b px-5 py-4">
          <h2 id="camera-settings-title" className="font-semibold">Camera settings · {camera}</h2>
          <button type="button" onClick={onClose} disabled={busy}
            className="rounded px-2 py-1 text-sm hover:bg-slate-100">Close</button>
        </header>
        <div className="grid gap-3 px-5 py-4">
          {controls && displayOrder.filter((key) => controls[key]).map((key) => {
            const control = controls[key];
            const id = `camera-setting-${key}`;
            return (
              <div key={key} className="grid grid-cols-[minmax(0,1fr)_minmax(0,1fr)] items-center gap-3">
                <label htmlFor={id} className="text-sm">{labels[key]}</label>
                {control.kind === 'bool' ? (
                  <input id={id} type="checkbox" checked={values[key] === 1}
                    disabled={busy || disabled(key)} onChange={(e) => change(key, Number(e.target.checked))} />
                ) : control.kind === 'menu' ? (
                  <select id={id} className="rounded border px-2 py-1 text-sm" value={values[key]}
                    disabled={busy || disabled(key)} onChange={(e) => change(key, Number(e.target.value))}>
                    {control.options.map((item) => <option key={item.value} value={item.value}>{item.label}</option>)}
                  </select>
                ) : (
                  <div className="flex items-center gap-2">
                    <input id={id} type="range" min={control.min} max={control.max} step={control.step}
                      className="min-w-0 flex-1" value={values[key]} disabled={busy || disabled(key)}
                      onChange={(e) => change(key, Number(e.target.value))} />
                    <output htmlFor={id} className="min-w-[3rem] text-right font-mono text-xs">{values[key]}</output>
                  </div>
                )}
              </div>
            );
          })}
          {!controls && !error && <p role="status" className="text-sm">Reading camera settings…</p>}
          {error && <p role="alert" className="text-sm text-red-700">{error}</p>}
          {notice && <p role="status" className="text-sm text-green-700">{notice}</p>}
        </div>
        <footer className="flex items-center justify-between gap-3 border-t px-5 py-4">
          <span className="text-xs text-slate-600">{saved ? 'Saved preset exists' : 'No saved preset'}</span>
          <button type="submit" disabled={!controls || busy}
            className="rounded bg-indigo-600 px-3 py-2 text-sm font-semibold text-white disabled:opacity-50">
            {busy ? 'Saving…' : 'Apply & Save'}
          </button>
        </footer>
      </form>
    </dialog>
  );
}
