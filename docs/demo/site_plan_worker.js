// The wall plan (site_plan.js) off the page's thread: the map can hold millions of points.
//   in:  {points: Float32Array (transferred), trajectory: Float64Array [x, y, ...] | null, title}
//   out: {segments, mainDirection, svg, dxf} or {error}
import { sitePlan, planSvg, planDxf, topView } from './site_plan.js';

self.onmessage = async ({ data }) => {
  try {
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
    self.postMessage({
      segments: plan.segments,
      mainDirection: plan.mainDirection,
      svg: planSvg(plan.segments, { trajectory: data.trajectory, title: data.title || '', background }),
      dxf: planDxf(plan.segments),
    });
  } catch (e) {
    self.postMessage({ error: e.message });
  }
};
