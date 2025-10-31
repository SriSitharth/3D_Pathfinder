// pathfinderWorker.js

// Listen for messages from main thread
self.onmessage = function (e) {
  const { grid, start, goal, penalty } = e.data;

  try {
    const path = aStar(grid, start, goal, penalty);
    self.postMessage({ success: true, path });
  } catch (err) {
    self.postMessage({ success: false, error: err.message });
  }
};

// Your A* function (same code you already have)
function aStar(grid, start, goal, penalty) {
  if (grid[start.z][start.y][start.x] === '#') {
    throw new Error("❌ Start inside obstacle");
  }
  if (grid[goal.z][goal.y][goal.x] === '#') {
    throw new Error("❌ Goal inside obstacle");
  }

  const startKey = `${start.x},${start.y},${start.z},0,0,0`;
  const goalKey = `${goal.x},${goal.y},${goal.z}`;
  const [gx, gy, gz] = [goal.x, goal.y, goal.z];

  const openSet = new Set([startKey]);
  const cameFrom = {};
  const gScore = { [startKey]: 0 };
  const fScore = { [startKey]: heuristic(start, goal) };
  const closedSet = new Set();

  let safety = 1500000;

  while (openSet.size > 0 && safety-- > 0) {
    let current = null;
    let minF = Infinity;

    for (const node of openSet) {
      if ((fScore[node] ?? Infinity) < minF) {
        minF = fScore[node];
        current = node;
      }
    }

    if (!current) break;

    const [cx, cy, cz] = current.split(',').map(Number);
    if (cx === gx && cy === gy && cz === gz) {
      return reconstructPath(cameFrom, current);
    }

    openSet.delete(current);
    closedSet.add(current);

    const [px, py, pz, pdx, pdy, pdz] = current.split(',').map(Number);

    for (const neighbor of getNeighbors(px, py, pz, grid)) {
      const neighborKey = `${neighbor.x},${neighbor.y},${neighbor.z},${neighbor.dx},${neighbor.dy},${neighbor.dz}`;

      if (closedSet.has(neighborKey)) continue;

      const isTurn = (pdx !== 0 || pdy !== 0 || pdz !== 0) &&
                     (neighbor.dx !== pdx || neighbor.dy !== pdy || neighbor.dz !== pdz);

      const stepCost = 1 + (isTurn ? penalty : 0);
      const tentativeG = gScore[current] + stepCost;

      if (!(neighborKey in gScore) || tentativeG < gScore[neighborKey]) {
        cameFrom[neighborKey] = current;
        gScore[neighborKey] = tentativeG;
        fScore[neighborKey] = tentativeG + heuristic(neighbor, goal);
        openSet.add(neighborKey);
      }
    }
  }

  throw new Error(safety <= 0 ? "⚠️ A* exited due to safety limit." : "❌ No path found.");
}

// Helper functions (keep same as before)
function heuristic(a, b) {
  return Math.abs(a.x - b.x) + Math.abs(a.y - b.y) + Math.abs(a.z - b.z);
}

function reconstructPath(cameFrom, current) {
  const path = [];
  while (current in cameFrom) {
    const [x, y, z] = current.split(',').map(Number);
    path.push({ x, y, z });
    current = cameFrom[current];
  }
  return path.reverse();
}

function getNeighbors(x, y, z, grid) {
  const dirs = [
    { dx: 1, dy: 0, dz: 0 },
    { dx: -1, dy: 0, dz: 0 },
    { dx: 0, dy: 1, dz: 0 },
    { dx: 0, dy: -1, dz: 0 },
    { dx: 0, dy: 0, dz: 1 },
    { dx: 0, dy: 0, dz: -1 },
  ];

  const neighbors = [];
  for (const { dx, dy, dz } of dirs) {
    const nx = x + dx, ny = y + dy, nz = z + dz;
    if (grid[nz] && grid[nz][ny] && grid[nz][ny][nx] !== '#') {
      neighbors.push({ x: nx, y: ny, z: nz, dx, dy, dz });
    }
  }
  return neighbors;
}