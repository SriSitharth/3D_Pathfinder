# 3D Pathfinding and Conduit Auto-Routing System

This project implements an automated **3D shortest path generation** system using the **A\* (A-Star) algorithm** to determine optimal routing paths inside building models.  
The system reads spatial and element data from Autodesk Revit, computes the collision-free shortest path in 3D, and visualizes it interactively in a **Three.js** web viewer. Optionally, the computed path can be **converted into conduits** directly inside Revit through a WPF-based Revit plugin.

---

## 🚀 Key Features

| Feature | Description |
|--------|-------------|
| **A\* Pathfinding in 3D** | Computes shortest path between two selected points inside the building model. |
| **Collision Avoidance** | Ensures generated path does not intersect with walls, floors, ducts, or other MEP elements. |
| **Revit API Integration (C#)** | Extracts building geometry + allows routing to be placed back into Revit as real conduits. |
| **Three.js Visualization** | Displays the building model and computed path with interactive 3D navigation. |
| **WPF Tools Panel** | UI inside Revit to select points, run pathfinding, manage routing presets. |
| **Conduit Auto-Creation** | Automatically generates Revit conduit elements following the computed path. |

---

## 🛠️ Tech Stack

| Layer | Technologies |
|------|--------------|
| **Frontend Visualization** | Three.js, HTML5, JavaScript |
| **Revit Plugin / Core Logic** | C#, Revit API, WPF |
| **Pathfinding Algorithm** | A\* Algorithm adapted for 3D grid / graph nodes |
| **Geometry Processing** | Custom voxelization + element collision checks |

---

## 📐 System Workflow

1. **User selects start and end points** inside Revit.
2. Plugin extracts building geometry and generates a **3D navigable grid/graph**.
3. The **A\*** algorithm computes the shortest collision-free route.
4. Path is **sent to Three.js viewer** for visualization.
5. If approved, user clicks **“Create Conduits”**.
6. Path is converted into actual **Revit model conduit elements**.

---
