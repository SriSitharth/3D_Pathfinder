import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { OrientedBox, MeshBVH, MeshBVHVisualizer } from 'three-mesh-bvh';
import data from '../input.json' assert { type: 'json' };

import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { computeBoundsTree, disposeBoundsTree, acceleratedRaycast } from 'three-mesh-bvh';

THREE.BufferGeometry.prototype.computeBoundsTree = computeBoundsTree;
THREE.BufferGeometry.prototype.disposeBoundsTree = disposeBoundsTree;
THREE.Mesh.prototype.raycast = acceleratedRaycast;

const scene = new THREE.Scene();
scene.background = new THREE.Color(0xf0f0f0);

const perspCamera = new THREE.PerspectiveCamera(75, window.innerWidth / window.innerHeight, 0.1, 1000);
perspCamera.position.set(20, 20, 20);
perspCamera.lookAt(0, 0, 0);

const renderer = new THREE.WebGLRenderer({ canvas: document.getElementById('three-canvas') });
renderer.setSize(window.innerWidth, window.innerHeight);

let controls = new OrbitControls(perspCamera, renderer.domElement);

scene.add(new THREE.AmbientLight(0xffffff, 0.6));
const dirLight = new THREE.DirectionalLight(0xffffff, 1);
dirLight.position.set(10, 20, 10);
scene.add(dirLight);
scene.add(new THREE.GridHelper(200, 50));
scene.add(new THREE.AxesHelper(5));

const meshList = [];

const glbUrl = new URL('../test.glb', import.meta.url);
const loader = new GLTFLoader();
loader.load(glbUrl.href, gltf => {

    const model = gltf.scene;
    const box = new THREE.Box3().setFromObject(model);
    const center = box.getCenter(new THREE.Vector3());
    model.position.sub(center);
    scene.add(model);

    gltf.scene.traverse((child) => {
        if (child.isMesh) {
            meshList.push(child);
        }
    });

    console.log("✅ GLB model loaded on startup");
}, undefined, error => {
    console.error("❌ Error loading GLB:", error);
});

const voxelSize = 0.2;
let minX, minZ, gridRows, gridCols;
let minY;
let grid3D = [];

// A* Pathfinding Algorithm
// function aStar(grid, start, goal, penalty) {

//     if (grid[start.z][start.y][start.x] === '#') {
//         console.error("❌ Start inside obstacle");
//         return null;
//     }
//     if (grid[goal.z][goal.y][goal.x] === '#') {
//         console.error("❌ Goal inside obstacle");
//         return null;
//     }
//     console.log("Starting A* from", start, "to", goal);

//     const startKey = `${start.x},${start.y},${start.z},0,0,0`;
//     const goalKey = `${goal.x},${goal.y},${goal.z}`;

//     const [gx, gy, gz] = [goal.x, goal.y, goal.z];

//     const openSet = new Set([startKey]);
//     const cameFrom = {};
//     const gScore = { [startKey]: 0 };
//     const fScore = { [startKey]: heuristic(start, goal) };
//     const closedSet = new Set();

//     let safety = 1500000; // limit steps to avoid infinite loop

//     while (openSet.size > 0 && safety-- > 0) {
//         let current = null;
//         let minF = Infinity;

//         // Find node with lowest fScore
//         for (const node of openSet) {
//             if ((fScore[node] ?? Infinity) < minF) {
//                 minF = fScore[node];
//                 current = node;
//             }
//         }

//         if (!current) break;

//         // Goal reached
//         // if (current === goalKey) {
//         //     return reconstructPath(cameFrom, goalKey);
//         // }

//         const [cx, cy, cz] = current.split(',').map(Number);
//         if (cx === gx && cy === gy && cz === gz) {
//             return reconstructPath(cameFrom, current);
//         }

//         openSet.delete(current);
//         closedSet.add(current);

//         const [px, py, pz, pdx, pdy, pdz] = current.split(',').map(Number);

//         for (const neighbor of getNeighbors(px, py, pz, grid)) {
//             const neighborKey = `${neighbor.x},${neighbor.y},${neighbor.z},${neighbor.dx},${neighbor.dy},${neighbor.dz}`;

//             if (closedSet.has(neighborKey)) continue;

//             const isTurn = (pdx !== 0 || pdy !== 0 || pdz !== 0) && (neighbor.dx !== pdx || neighbor.dy !== pdy || neighbor.dz !== pdz);
//             const stepCost = 1 + (isTurn ? penalty : 0); // 0.5 penalty per turn

//             const tentativeG = gScore[current] + stepCost;

//             // const tentativeG = gScore[current] + 1;

//             if (!(neighborKey in gScore) || tentativeG < gScore[neighborKey]) {
//                 cameFrom[neighborKey] = current;
//                 gScore[neighborKey] = tentativeG;
//                 fScore[neighborKey] = tentativeG + heuristic(neighbor, goal);
//                 openSet.add(neighborKey);
//             }
//         }
//     }

//     if (safety <= 0) {
//         console.warn("⚠️ A* exited due to safety limit. Possibly infinite loop.");
//     } else {
//         console.warn("❌ No path found.");
//     }

//     return null;
// }


// function getNeighbors(x, y, z, grid) {
//     const directions = [
//         [1, 0, 0], [-1, 0, 0],  // X+
//         [0, 1, 0], [0, -1, 0],  // Y+
//         [0, 0, 1], [0, 0, -1],  // Z+
//     ];
//     const neighbors = [];


//     for (const [dx, dy, dz] of directions) {
//         const nx = x + dx, ny = y + dy, nz = z + dz;
//         if (
//             nz >= 0 && nz < grid.length &&
//             ny >= 0 && ny < grid[0].length &&
//             nx >= 0 && nx < grid[0][0].length &&
//             grid[nz][ny][nx] !== '#'
//         ) {
//             neighbors.push({ x: nx, y: ny, z: nz, dx, dy, dz });
//         }
//     }
//     return neighbors;
// }

// function heuristic(a, b) {
//     return Math.abs(a.x - b.x) + Math.abs(a.y - b.y) + Math.abs(a.z - b.z);
// }

// function reconstructPath(cameFrom, goalKey) {
//     const path = [];
//     let current = goalKey;

//     while (current in cameFrom) {
//         const [x, y, z] = current.split(',').map(Number);
//         path.unshift({ x, y, z });
//         current = cameFrom[current];
//     }

//     // Add start node
//     const [sx, sy, sz] = current.split(',').map(Number);
//     path.unshift({ x: sx, y: sy, z: sz });

//     return path;
// }


function findNearestDot(grid, start) {
    const directions = [
        [1, 0, 0], [-1, 0, 0],  // x-axis
        [0, 1, 0], [0, -1, 0],  // y-axis
        [0, 0, 1], [0, 0, -1]   // z-axis
    ];

    const [sz, sy, sx] = [grid.length, grid[0].length, grid[0][0].length];
    const visited = new Set();

    let startX = Math.max(0, Math.min(sx - 1, start.x));
    let startY = Math.max(0, Math.min(sy - 1, start.y));
    let startZ = Math.max(0, Math.min(sz - 1, start.z));

    const queue = [{ x: startX, y: startY, z: startZ }];

    while (queue.length > 0) {
        const { x, y, z } = queue.shift();
        const key = `${x},${y},${z}`;
        if (visited.has(key)) continue;
        visited.add(key);

        // ✅ Found a "."
        if (grid[z][y][x] === ".") {
            return { x, y, z };
        }

        // Explore neighbors
        for (const [dx, dy, dz] of directions) {
            const nx = x + dx, ny = y + dy, nz = z + dz;
            if (
                nx >= 0 && nx < sx &&
                ny >= 0 && ny < sy &&
                nz >= 0 && nz < sz
            ) {
                queue.push({ x: nx, y: ny, z: nz });
            }
        }
    }

    return null; // not found
}


function drawCell(cell, color) {
    const cube = new THREE.Mesh(
        new THREE.BoxGeometry(voxelSize, voxelSize, voxelSize),
        new THREE.MeshBasicMaterial({ color: color })
    );
    cube.position.set(
        minX + cell.x * voxelSize + voxelSize / 2,
        minY + cell.y * voxelSize + voxelSize / 2,
        minZ + cell.z * voxelSize + voxelSize / 2
    );
    scene.add(cube);
}

function safeMergeGeometries(geometries) {
    const normalized = geometries.map((g) => {
        if (!g.attributes.uv) {
            const uvAttr = new THREE.BufferAttribute(new Float32Array((g.attributes.position.count * 2)), 2);
            g.setAttribute('uv', uvAttr);
        }
        return g;
    });
    return mergeGeometries(normalized, false);
}

let previousData = null;
let isFirstRun = true;

async function checkJSONUpdate() {
    try {
        // const newData = {
        //     StartPoint: data.StartPoint,
        //     GoalPoint: data.GoalPoint,
        //     TurnsReducer: data.TurnsReducer,
        // };

        const newData = {
            StartPoint: { X: -106.6102, Y: -1152.2549, Z: 3090.2721 },
            GoalPoint: { X: -117.302864, Y: -1026.0305, Z: 3095 },
            TurnsReducer: 0.5,
        };

        // if (isFirstRun) {
        //     previousData = newData;
        //     isFirstRun = false;
        //     console.log("First run skipped");
        //     return;
        // }

        if (
            !previousData ||
            JSON.stringify(previousData.StartPoint) !== JSON.stringify(newData.StartPoint) ||
            JSON.stringify(previousData.GoalPoint) !== JSON.stringify(newData.GoalPoint)
        ) {
            previousData = newData;
            console.log("JSON Data changed! Start and Goal:", newData.StartPoint, newData.GoalPoint);

            startPathFinding(newData);
        }
    } catch (err) {
        console.error("Error fetching JSON:", err);
    }
}

// checkJSONUpdate();
// setInterval(checkJSONUpdate, 5000);
const newData = {
    StartPoint: { X: -15, Y: -2, Z: 0 },
    GoalPoint: { X: 15, Y: 2, Z: 0 },
    TurnsReducer: 0.5,
};

const pathWorker = new Worker(new URL('./pathfinderWorker.js', import.meta.url), {
  type: 'module',
});

pathWorker.onmessage = function (e) {
  const { success, path, error } = e.data;

  if (success) {
    console.log("✅ Path found:", path);
    

        const worldPath = path.map(({ x, y, z }) => {
            return {
                x: minX + x * voxelSize + voxelSize / 2,
                y: minY + y * voxelSize + voxelSize / 2,
                z: minZ + z * voxelSize + voxelSize / 2
            };
        });

        const dataStr = "data:text/json;charset=utf-8," + encodeURIComponent(JSON.stringify(worldPath, null, 2));
        const dlAnchor = document.createElement("a");
        dlAnchor.setAttribute("href", dataStr);
        dlAnchor.setAttribute("download", "output.json");
        dlAnchor.click();

        path.forEach(({ x, y, z }) => {
            const cube = new THREE.Mesh(
                new THREE.BoxGeometry(voxelSize, voxelSize, voxelSize),
                new THREE.MeshBasicMaterial({ color: 0xffff00 })
            );
            cube.position.set(
                minX + x * voxelSize + voxelSize / 2,
                minY + y * voxelSize + voxelSize / 2,
                minZ + z * voxelSize + voxelSize / 2
            );
            scene.add(cube);
        });

  } else {
    console.error("❌ Worker error:", error);
  }
};

function runPathFinding(grid, start, goal, penalty) {
  pathWorker.postMessage({ grid, start, goal, penalty });
}

document.getElementById('createVoxel').addEventListener('click', async () =>  {
    showLoading();
    await new Promise(resolve => setTimeout(resolve, 50));
    try {
        await startPathFinding(newData);
    } finally {
        hideLoading(); // 👈 always hide loader when done
    }
});


async function startPathFinding(data, retry = true) {
    if (meshList.length === 0) {
        alert("Please import a model first.");
        return;
    }

    const combinedBox = new THREE.Box3();
    meshList.forEach(mesh => {
        if (mesh.visible) {
            mesh.updateMatrixWorld(true);
            combinedBox.expandByObject(mesh);
        }
    });

    combinedBox.expandByScalar(1.0)

    const geometries = meshList.map(mesh => {
        if (!mesh.visible) return null;
        const geom = mesh.geometry.clone();
        geom.applyMatrix4(mesh.matrixWorld);
        geom.computeBoundingBox();
        return geom;
    }).filter(geom => geom !== null);

    if (geometries.length === 0) {
        console.warn("⚠️ No visible geometries left to pathfind on");
        return;
    }

    const mergedGeometry = safeMergeGeometries(geometries);
    if (!mergedGeometry) {
        console.error("❌ mergeGeometries failed. Aborting pathfinding.");
        return;
    }
    // const mergedGeometry = mergeGeometries(geometries);
    mergedGeometry.computeBoundingBox();
    mergedGeometry.computeBoundsTree();

    const gridMin = combinedBox.min;
    const gridMax = combinedBox.max;

    minX = gridMin.x;
    minY = gridMin.y;
    minZ = gridMin.z;

    const gridSizeX = Math.ceil((gridMax.x - gridMin.x) / voxelSize);
    const gridSizeY = Math.ceil((gridMax.y - gridMin.y) / voxelSize);
    const gridSizeZ = Math.ceil((gridMax.z - gridMin.z) / voxelSize);

    // Initialize 3D grid
    grid3D = Array(gridSizeZ).fill(null).map(() =>
        Array(gridSizeY).fill(null).map(() =>
            Array(gridSizeX).fill('.')
        )
    );

    const gridWidth = gridMax.x - gridMin.x;
    const gridDepth = gridMax.y - gridMin.y;

    gridCols = Math.ceil(gridWidth / voxelSize);
    gridRows = Math.ceil(gridDepth / voxelSize);


    for (let x = gridMin.x; x < gridMax.x; x += voxelSize) {
        for (let y = gridMin.y; y < gridMax.y; y += voxelSize) {
            for (let z = gridMin.z; z < gridMax.z; z += voxelSize) {

                const xi = Math.floor((x - gridMin.x) / voxelSize);
                const yi = Math.floor((y - gridMin.y) / voxelSize);
                const zi = Math.floor((z - gridMin.z) / voxelSize);

                const voxelGeometry = new THREE.BoxGeometry(voxelSize, voxelSize, voxelSize);
                voxelGeometry.translate(x + voxelSize / 2, y + voxelSize / 2, z + voxelSize / 2);
                voxelGeometry.computeBoundingBox();
                voxelGeometry.computeBoundsTree();

                const hit = mergedGeometry.boundsTree.intersectsGeometry(voxelGeometry, new THREE.Matrix4());

                if (hit) {
                    grid3D[zi][yi][xi] = '#';
                }

                //     if(hit){
                //     const color = hit ? 0xff0000 : 0x00ff00;
                //     const cube = new THREE.Mesh(
                //         new THREE.BoxGeometry(voxelSize, voxelSize, voxelSize),
                //         new THREE.MeshBasicMaterial({ color, opacity: 0.2, transparent: true })
                //     );
                //     cube.position.set(x + voxelSize / 2, y + voxelSize / 2, z + voxelSize / 2);
                //     scene.add(cube);
                // }

            }
        }
    }

    let start, goal;
    console.log("Start, Goal, Penalty", data);

    if (data && data.StartPoint && data.GoalPoint && data.TurnsReducer !== undefined) {
        start = {
            x: Math.floor((data.StartPoint.X - minX) / voxelSize),
            y: Math.floor((data.StartPoint.Y - minY) / voxelSize),
            z: Math.floor((data.StartPoint.Z - minZ) / voxelSize),
        };

        goal = {
            x: Math.floor((data.GoalPoint.X - minX) / voxelSize),
            y: Math.floor((data.GoalPoint.Y - minY) / voxelSize),
            z: Math.floor((data.GoalPoint.Z - minZ) / voxelSize),
        };

        let nearestStart = findNearestDot(grid3D, start);
        let nearestGoal = findNearestDot(grid3D, goal);

        let turnsPenalty = data.TurnsReducer;

        drawCell(start, '#0000ff');
        drawCell(goal, '#ff0080');

        console.log("Start, Goal, Penalty", start, goal, turnsPenalty);
        runPathFinding(grid3D, nearestStart, nearestGoal, turnsPenalty);
    }

}

function showLoading() {
    document.getElementById('loading').style.display = 'flex';
}

function hideLoading() {
    document.getElementById('loading').style.display = 'none';
}


function animate() {
    requestAnimationFrame(animate);
    controls.update();
    renderer.render(scene, perspCamera);
}

animate();