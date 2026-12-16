# Fleetwise — Warehouse Fleet Planner

A small, explainable warehouse simulator. The React interface edits a grid and shows robot routes; the Express API validates and stores planning runs; a dependency-free C++17 command-line engine calculates routes. It includes a JavaScript fallback so the app can be explored before the C++ compiler is configured.

## Stack

- C++17 and CMake for path planning
- React and JavaScript for the dashboard
- Node.js and Express for the REST API
- MongoDB through Mongoose when `MONGODB_URI` is configured
- Local JSON history when MongoDB is not configured

## Run locally

Requirements: Node.js 18+, npm, and (to use the C++ engine) CMake plus a C++17 compiler. MongoDB is optional.

1. From the project root, install dependencies:

   ```sh
   npm install
   npm run install:all
   ```

2. Build the C++ planner (optional; when unavailable the API uses the JS fallback):

   ```sh
   npm run planner:build
   ```

3. Start API and web app:

   ```sh
   npm run dev
   ```

   Open `http://localhost:5173`. The API listens at `http://localhost:5000`.

4. Optional MongoDB: copy `backend/.env.example` to `backend/.env` and set `MONGODB_URI`. Without it, run history is saved to `backend/data/runs.json`.

## Deploy to Render

The included `render.yaml` deploys the React site, Express API, and compiled C++ planner as one web service. The build compiles the planner with `g++`, builds the Vite app with `/api` as its API base, and the Express server serves both the API and `frontend/dist` from the same HTTPS origin.

1. Push this project to a GitHub repository.
2. In Render, create a Blueprint from that repository and select `render.yaml`.
3. Provide `MONGODB_URI` when prompted. Use a MongoDB Atlas connection string with network access configured for the deployed service. Run history uses local JSON when this is omitted, but hosted files can be replaced during redeploys, so MongoDB is needed for durable history.
4. Wait for the deploy to finish, then verify `/api/health` reports `cpp: true` and `database: MongoDB`. Open the service URL and run a sample scenario.

Render documents Blueprint services, build and start commands, and dashboard-provided secret variables in its [Blueprint reference](https://render.com/docs/blueprint-spec) and [Express deployment guide](https://render.com/docs/deploy-node-express-app).

## How to use

- Select an algorithm and click **Run planner**.
- Click open map cells with the wall tool to toggle obstacles.
- Select a robot, then use the start or goal tool and click a free cell.
- Add or remove robots in the planner panel.
- Use the play button or timeline slider to replay the planned paths.
- Planning runs are retained locally or in MongoDB and appear in Recent Activity.

## Algorithms in this version

- **A\*** plans a shortest path for each robot independently. It does not coordinate robots, so paths may conflict.
- **Prioritized planning** plans in robot order and reserves earlier paths in time.
- **CBS** plans individual paths, detects the first shared-cell or edge-swap conflict, adds a constraint for one robot, and replans it. Search is capped at 1,500 high-level iterations and may report no solution if that cap is reached.
- **ECBS** uses a bounded high-level search: among nodes within `weight ×` the current lowest path cost, it expands the node with the fewest conflicts. Low-level paths still use A*. This keeps the speed-versus-cost idea visible without introducing a separate focal-search data structure.

The initial scope intentionally avoids physical robot dynamics, sensors, and production warehouse integrations. The focus is discrete grid routing and explaining the algorithms.

## API

- `GET /api/health` — service and storage status
- `GET /api/scenario` — starter warehouse map
- `POST /api/plan` — validate scenario, plan routes, save run
- `GET /api/runs` — recent runs
- `GET /api/runs/:id` — a stored run
- `DELETE /api/runs` — clear run history

## Data format

Grid rows contain `#` obstacles and `.` open cells. Coordinates are `[x, y]`, with `x` increasing across columns and `y` increasing down rows. Every robot has an integer ID, start, and goal.

## Build notes

The C++ planner reads one JSON scenario from stdin and writes a JSON result to stdout. It has no third-party C++ dependencies. CMake outputs `planner-cpp/build/warehouse_planner` (or the platform executable); the API checks Windows single- and multi-configuration paths plus the Linux path used by Render. If the executable is missing or fails, the API uses the JavaScript planner fallback.

## Next learning steps

1. Walk through `planner-cpp/src/main.cpp`: input → A* → conflict detection → constraint and replan.
2. Add unit tests for path validity, vertex conflicts, and edge swaps.
3. Add a time-aware SIPP implementation after the basic CBS flow is understood.
4. Benchmark planning time and route cost as robot count grows.
