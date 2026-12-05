import React, { useMemo } from 'react';
import RobotViewer3D from '../RobotViewer3D';

export function selectReplayArm(jointData, side) {
  const prefix = `${side}.`;
  const columns = jointData.names.flatMap((name, index) => name.startsWith(prefix) ? [index] : []);
  const width = jointData.names.length;
  return {
    timestamps: jointData.timestamps,
    names: columns.map((column) => jointData.names[column].slice(prefix.length)),
    positions: jointData.timestamps.flatMap((_, frame) => (
      columns.map((column) => jointData.positions[frame * width + column])
    )),
  };
}

function Viewer3DPanel({
  robotType,
  jointTimestamps,
  jointNames,
  jointPositions,
  actionTimestamps,
  actionNames,
  actionValues,
  urdfPath,
  endEffectorLinks,
  currentTime,
  isPlaying,
  playbackSpeed,
}) {
  const jointData = useMemo(() => ({
    timestamps: jointTimestamps,
    names: jointNames,
    positions: jointPositions,
  }), [jointTimestamps, jointNames, jointPositions]);

  const actionData = useMemo(() => ({
    timestamps: actionTimestamps,
    names: actionNames,
    values: actionValues,
  }), [actionTimestamps, actionNames, actionValues]);

  const models = useMemo(() => robotType === 'omx_dual'
    ? [
      { label: 'L Follower', data: selectReplayArm(jointData, 'left') },
      { label: 'R Follower', data: selectReplayArm(jointData, 'right') },
    ]
    : [{ label: '3D Robot View', data: jointData }], [jointData, robotType]);

  return (
    <div className={`grid w-full h-full min-h-0 min-w-0 gap-1 ${models.length === 2 ? 'grid-cols-2' : 'grid-cols-1'}`}>
      {models.map(({ label, data }) => (
        <section key={label} aria-label={label} className="flex min-h-0 min-w-0 flex-col overflow-hidden rounded-lg bg-gray-900">
          <div className="px-2 py-1 text-xs font-medium text-white">{label}</div>
          <div className="relative min-h-0 flex-1">
            <RobotViewer3D
              mode="replay"
              robotTypeOverride={robotType}
              jointData={data}
              actionData={actionData}
              urdfPathOverride={urdfPath}
              endEffectorLinksOverride={endEffectorLinks}
              currentTime={currentTime}
              isPlaying={isPlaying}
              playbackSpeed={playbackSpeed}
            />
          </div>
        </section>
      ))}
    </div>
  );
}

export default React.memo(Viewer3DPanel);
