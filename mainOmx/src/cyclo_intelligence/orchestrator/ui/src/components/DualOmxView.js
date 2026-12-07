import React, { useEffect, useState } from 'react';
import { useRosServiceCaller } from '../hooks/useRosServiceCaller';
import RobotViewer3D from './RobotViewer3D';

export default function DualOmxView({ showInferencePreview = false }) {
  const { getRobotInfo } = useRosServiceCaller();
  const [models, setModels] = useState([]);
  const [error, setError] = useState(false);

  useEffect(() => {
    let cancelled = false;
    async function load() {
      try {
        const info = await getRobotInfo();
        if (!info?.success || info.robot_type !== 'omx_dual' || !info.urdf_path ||
            info.state_joint_topics?.length !== 2) {
          throw new Error('Expected two OMX state topics');
        }
        if (!cancelled) {
          setModels(info.state_joint_topics.map((topic, index) => ({
            label: index === 0 ? 'L Follower' : 'R Follower',
            previewJointPrefix: index === 0 ? 'left.' : 'right.',
            topics: [topic],
            urdf: info.urdf_path,
          })));
        }
      } catch (_error) {
        if (!cancelled) setError(true);
      }
    }
    load();
    return () => { cancelled = true; };
  }, [getRobotInfo]);

  if (error) return <p role="alert">Could not load OMX Dual. Select omx_dual again from Home.</p>;
  if (!models.length) return <p role="status">Loading OMX Dual</p>;
  return (
    <div className="grid h-full max-h-[240px] min-w-0 grid-cols-2 gap-2">
      {models.map(({ label, previewJointPrefix, topics, urdf }) => (
        <section key={topics[0]} aria-label={label} className="flex min-h-0 min-w-0 flex-col">
          <h3 className="px-2 text-sm font-semibold">{label}</h3>
          <div className="min-h-0 flex-1 overflow-hidden rounded-xl">
            <RobotViewer3D
              urdfPathOverride={urdf}
              stateJointTopicsOverride={topics}
              showLiveStatus
              showSourceSelector={showInferencePreview}
              defaultVisualizationSource={showInferencePreview ? 'action' : 'state'}
              previewJointPrefix={previewJointPrefix}
            />
          </div>
        </section>
      ))}
    </div>
  );
}
