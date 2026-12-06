// Editing the finished map in the page: the points inside a box drawn on the screen are deleted,
// and each deletion can be undone. The page keeps its map in flat typed arrays (positions as
// drawn, odometry-frame positions, colours, submap ids), and the download saves the points as
// drawn, so deleting from those arrays removes the points from the saved map too.
// No three.js here, so web/map_edit_check.mjs runs it in Node.

// Indices (ascending) of the points whose projection falls inside `rect`.
// positions: x y z per point; m: the 4x4 world -> clip matrix, column-major (three.js
// Matrix4.elements: projection x view x the map group's world matrix); rect: { x0, y0, x1, y1 }
// in normalized device coordinates (-1..1, y up). Points behind the camera are never selected.
export function selectInRect(positions, count, m, rect) {
  const x0 = Math.min(rect.x0, rect.x1), x1 = Math.max(rect.x0, rect.x1);
  const y0 = Math.min(rect.y0, rect.y1), y1 = Math.max(rect.y0, rect.y1);
  const out = new Uint32Array(count);
  let n = 0;
  for (let i = 0; i < count; i++) {
    const x = positions[i * 3], y = positions[i * 3 + 1], z = positions[i * 3 + 2];
    const w = m[3] * x + m[7] * y + m[11] * z + m[15];
    if (!(w > 0)) continue;
    const u = (m[0] * x + m[4] * y + m[8] * z + m[12]) / w;
    if (u < x0 || u > x1) continue;
    const v = (m[1] * x + m[5] * y + m[9] * z + m[13]) / w;
    if (v < y0 || v > y1) continue;
    out[n++] = i;
  }
  return out.slice(0, n);
}

// Deletes the points `indices` (ascending, unique, below count) from every array of `arrays`
// ({ array, width }: width values per point), keeping the others in their order.
// Returns the new count and what undo needs: the indices and each array's deleted values.
export function removeIndices(arrays, count, indices) {
  const saved = arrays.map(({ array, width }) => new array.constructor(indices.length * width));
  for (let k = 0; k < indices.length; k++) {
    const i = indices[k];
    arrays.forEach(({ array, width }, a) => saved[a].set(array.subarray(i * width, i * width + width), k * width));
  }
  let kept = 0;
  let k = 0;
  for (let i = 0; i < count; i++) {
    if (k < indices.length && indices[k] === i) { k++; continue; }
    if (kept !== i) {
      for (const { array, width } of arrays) array.copyWithin(kept * width, i * width, i * width + width);
    }
    kept++;
  }
  return { count: kept, removed: { indices: Uint32Array.from(indices), saved } };
}

// Undoes removeIndices: puts the deleted points back where they were. Returns the new count.
// The arrays must have room for count + removed.indices.length points.
export function restoreIndices(arrays, count, removed) {
  const { indices, saved } = removed;
  let kept = count - 1;
  let k = indices.length - 1;
  // From the end backwards: every write lands at or after the point it reads, so nothing is
  // overwritten before it is moved.
  for (let dst = count + indices.length - 1; dst >= 0; dst--) {
    if (k >= 0 && indices[k] === dst) {
      arrays.forEach(({ array, width }, a) => array.set(saved[a].subarray(k * width, k * width + width), dst * width));
      k--;
    } else {
      if (kept !== dst) {
        for (const { array, width } of arrays) array.copyWithin(dst * width, kept * width, kept * width + width);
      }
      kept--;
    }
  }
  return count + indices.length;
}

// Moves point offsets (such as the first point of each odometry frame) past a deletion: each
// offset loses the number of deleted indices below it. offsets[0 .. length) is changed in place.
export function remapOffsets(offsets, length, indices) {
  for (let f = 0; f < length; f++) {
    const o = offsets[f];
    let lo = 0, hi = indices.length;  // count of indices < o
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (indices[mid] < o) lo = mid + 1; else hi = mid;
    }
    offsets[f] = o - lo;
  }
}
