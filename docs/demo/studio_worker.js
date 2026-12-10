// The finishing tools' heavy work off the page's thread (the map can hold millions of points).
//   in:  {tool: 'plan', points: Float32Array (transferred), trajectory: Float64Array [x, y, ...] | null, title}
//   out: {segments, mainDirection, svg, dxf}                         the wall plan (site_plan.js)
//   in:  {tool: 'stray', points, trajectory: Float64Array [x, y, z, ...] | null, level}
//   out: {flags: Uint8Array}                                         stray points (noise_filter.js)
//   or {error} for either.
import { sitePlan, planSvg, planDxf, topView } from './site_plan.js';
import { STRAY_LEVELS, strayPointsAlongPath } from './noise_filter.js';

async function wallPlan(data) {
  const plan = sitePlan(data.points);
  let background = null;
  const view = topView(data.points);
  if (view && typeof OffscreenCanvas !== 'undefined') {
    const canvas = new OffscreenCanvas(view.width, view.height);
    canvas.getContext('2d').putImageData(new ImageData(view.data, view.width, view.height), 0, 0);
    const blob = await canvas.convertToBlob({ type: 'image/png' });
    const href = new FileReaderSync().readAsDataURL(blob);
    background = { href, minX: view.minX, minY: view.minY, maxX: view.maxX, maxY: view.maxY };
  }
  return {
    segments: plan.segments,
    mainDirection: plan.mainDirection,
    svg: planSvg(plan.segments, { trajectory: data.trajectory, title: data.title || '', background }),
    dxf: planDxf(plan.segments),
  };
}

self.onmessage = async ({ data }) => {
  try {
    if (data.tool === 'plan') {
      self.postMessage(await wallPlan(data));
    } else if (data.tool === 'stray') {
      const flags = strayPointsAlongPath(data.points, data.points.length / 3, data.trajectory, STRAY_LEVELS[data.level]);
      self.postMessage({ flags }, [flags.buffer]);
    } else {
      throw new Error(`unknown tool ${data.tool}`);
    }
  } catch (e) {
    self.postMessage({ error: e.message });
  }
};
