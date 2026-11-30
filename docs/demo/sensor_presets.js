// Sensor presets for an uploaded bag: pick the LiDAR instead of writing the odometry's JSON. Each
// preset is the RKO-LIO parameters of a file in lidarslam/param/ (web/sensor_presets_check.js keeps
// them equal), without the rig-specific extrinsics unless the preset is for that rig. guess() reads
// the doctor's summary (frame ids, PointCloud2 field names, points per scan) and returns the preset
// that most likely fits, with the reason.
//
//   SensorPresets.PRESETS            -> [{ id, source, params }]
//   SensorPresets.paramsFor(id, base) -> the odometry parameters: base, then the preset's values
//   SensorPresets.guess(summary)      -> { id, reason } (reason: frame, fields or default)
/* exported SensorPresets */
'use strict';

const SensorPresets = (() => {
  const IDENTITY = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
  // The spinning-LiDAR settings of lidarslam/param/rko_lio_ntu_viral.yaml (an Ouster OS1-16),
  // without that rig's LiDAR-to-IMU extrinsic.
  const SPINNING = {
    deskew: true,
    voxel_size: 1.5,
    icp_keypoint_voxel_multiplier: 1.5,
    max_points_per_voxel: 20,
    min_range: 1.0,
    max_range: 100.0,
    max_correspondence_distance: 0.5,
    double_downsample: true,
  };
  const PRESETS = [
    {
      id: 'livox_mid360',
      source: 'lidarslam/param/rko_lio_mid360.yaml',
      params: {
        extrinsic_imu2base_quat_xyzw_xyz: IDENTITY,
        extrinsic_lidar2base_quat_xyzw_xyz: IDENTITY,
        initialization_phase: true,
      },
    },
    {
      id: 'livox_mid360_outdoor',
      source: 'lidarslam/param/rko_lio_mid360_handheld_outdoor.yaml',
      params: {
        extrinsic_imu2base_quat_xyzw_xyz: IDENTITY,
        extrinsic_lidar2base_quat_xyzw_xyz: IDENTITY,
        initialization_phase: true,
        deskew: true,
        voxel_size: 0.5,
        max_points_per_voxel: 20,
        min_range: 1.0,
        max_range: 100.0,
        max_correspondence_distance: 0.5,
        double_downsample: true,
        gravity_window_alignment: true,
        gravity_window_sec: 40.0,
        gravity_alignment_relevel_map: true,
        max_scan_delta_sec: 3.0,
        min_icp_keypoints: 100,
      },
    },
    {
      id: 'ouster',
      source: 'lidarslam/param/rko_lio_ntu_viral.yaml',
      params: { initialization_phase: true, ...SPINNING },
    },
    {
      id: 'ntu_viral',
      source: 'lidarslam/param/rko_lio_ntu_viral.yaml',
      params: {
        extrinsic_imu2base_quat_xyzw_xyz: IDENTITY,
        extrinsic_lidar2base_quat_xyzw_xyz: [0.0, 0.0, 0.0, 1.0, -0.05, 0.0, 0.055],
        initialization_phase: true,
        ...SPINNING,
        gravity_window_alignment: false,
        samplewise_gyro_deskew: false,
      },
    },
    {
      id: 'velodyne',
      source: 'lidarslam/param/rko_lio_ntu_viral.yaml',
      params: { initialization_phase: true, ...SPINNING },
    },
    {
      id: 'hesai',
      source: 'lidarslam/param/rko_lio_ntu_viral.yaml',
      params: { initialization_phase: true, ...SPINNING },
    },
    {
      id: 'generic',
      source: 'docs/demo/params.json',
      params: {},
    },
  ];
  const byId = Object.fromEntries(PRESETS.map((p) => [p.id, p]));

  // The page's parameters for a preset: the demo's base parameters (topics, frame, IMU unit) and
  // then the preset's values. Values the preset does not set keep the odometry's defaults.
  function paramsFor(id, base = {}) {
    const preset = byId[id] || byId.generic;
    return JSON.parse(JSON.stringify({ ...base, ...preset.params }));
  }

  // Which sensor recorded the bag. Frame ids first (drivers name their frames), then the
  // PointCloud2 fields each driver writes, then the default.
  function guess(summary) {
    if (!summary) return { id: 'generic', reason: 'default' };
    const frames = `${summary.lidarFrame || ''} ${summary.imuFrame || ''} ${summary.lidarTopic || ''}`.toLowerCase();
    const fields = new Set(summary.fields || []);
    if (/livox|mid.?360|avia/.test(frames)) return { id: 'livox_mid360', reason: 'frame' };
    if (/ouster|os_sensor|os_lidar|os1|os0|os2/.test(frames)) return { id: 'ouster', reason: 'frame' };
    if (/velodyne|vlp|hdl/.test(frames)) return { id: 'velodyne', reason: 'frame' };
    if (/hesai|pandar|xt32/.test(frames)) return { id: 'hesai', reason: 'frame' };
    if (fields.has('offset_time') || fields.has('line') || fields.has('tag')) return { id: 'livox_mid360', reason: 'fields' };
    if (fields.has('t') && (fields.has('reflectivity') || fields.has('ambient') || fields.has('range'))) {
      return { id: 'ouster', reason: 'fields' };
    }
    if (fields.has('ring') && fields.has('time')) return { id: 'velodyne', reason: 'fields' };
    if (fields.has('ring') && fields.has('timestamp')) return { id: 'hesai', reason: 'fields' };
    return { id: 'generic', reason: 'default' };
  }

  return { PRESETS, paramsFor, guess };
})();

if (typeof module !== 'undefined') module.exports = SensorPresets;
