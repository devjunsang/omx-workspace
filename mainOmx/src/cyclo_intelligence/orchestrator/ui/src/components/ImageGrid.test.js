import { assignTopicsToLayout, buildTopicRotationMap, normalizeRotationDeg } from './ImageGrid';

test('assigns all four configured cameras in order and retains the smaller layout order', () => {
  const topics = ['camera1', 'camera2', 'camera3', 'camera4'];
  expect(assignTopicsToLayout(topics)).toEqual(topics);
  expect(assignTopicsToLayout(topics.slice(0, 2))).toEqual(['camera2', 'camera1', null, null]);
});

describe('ImageGrid rotation helpers', () => {
  test('normalizes camera rotations to css-friendly degrees', () => {
    expect(normalizeRotationDeg(0)).toBe(0);
    expect(normalizeRotationDeg(270)).toBe(270);
    expect(normalizeRotationDeg(-90)).toBe(270);
    expect(normalizeRotationDeg(450)).toBe(90);
    expect(normalizeRotationDeg(undefined)).toBe(0);
  });

  test('maps rotation_deg_list by matching image_topic_list index', () => {
    expect(buildTopicRotationMap(
      ['/zed/image/compressed', '/camera_left/image/compressed'],
      [0, 270]
    )).toEqual({
      '/zed/image/compressed': 0,
      '/camera_left/image/compressed': 270,
    });
  });

  test('defaults missing rotation entries to zero', () => {
    expect(buildTopicRotationMap(
      ['/zed/image/compressed', '/camera_left/image/compressed'],
      [270]
    )).toEqual({
      '/zed/image/compressed': 270,
      '/camera_left/image/compressed': 0,
    });
  });
});
