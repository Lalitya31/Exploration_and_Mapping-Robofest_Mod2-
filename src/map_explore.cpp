// robofest_map_explore.cpp
// Single-file simulator for:
//  - Line-based exploration (Left-hand rule) -> path logging -> graph build
//  - Wall-based exploration (2D grid: 1 free / 0 wall) -> Flood Fill distances -> A*/Dijkstra-style shortest-path extraction
//  - CLI ASCII visualiser for both modes
//
// Compile:
//   g++ -std=c++17 -O2 robofest_map_explore.cpp -o robo
// Run examples:
//   ./robo line      # runs line-based simulation
//   ./robo wall      # runs wall-based simulation (predefined grid)
//   ./robo wall random 7 11   # optional grid size (rows cols) with random maze
//
// Notes: This is a simulation & mapping tool (no hardware). Adapt logic to embedded C++ for real robot.

#include<bits/stdc++.h>
using namespace std;

/* ------------------------------
   Utility / Printing
   ------------------------------ */

void clr() { cout << "\033[2J\033[1;1H"; } // clear terminal (if supported)
void pause_for_enter() { cout << "\nPress Enter to continue..."; cin.ignore(numeric_limits<streamsize>::max(),'\n'); }

/* ------------------------------
   LINE-BASED (Left-hand rule) Simulation
   - Simulate sequence of junctions and options
   - Log moves L/R/S/B
   - Build simple graph of junctions
   - Visualise choices as a small textual graph
   ------------------------------ */

struct LineExplorer {
    vector<char> log_moves; // 'L','R','S','B'
    // Simulate exploration: receive vector<set<char>>: available options at each junction
    void explore(const vector<set<char>>& junctions) {
        for (auto &opts : junctions) {
            // Left-hand rule preference: L > S > R > B
            char move = 'B';
            if (opts.count('L')) move = 'L';
            else if (opts.count('S')) move = 'S';
            else if (opts.count('R')) move = 'R';
            else move = 'B';
            log_moves.push_back(move);
        }
    }

    // Convert log to directed graph nodes J0 (start), J1, ...
    map<string, vector<pair<string,char>>> build_graph() {
        map<string, vector<pair<string,char>>> g;
        string cur = "Start";
        int id = 1;
        for (char m : log_moves) {
            string nxt = "J" + to_string(id++);
            g[cur].push_back({nxt, m});
            cur = nxt;
        }
        return g;
    }

    void print_log() {
        cout << "Line Explorer - Move Log (" << log_moves.size() << "): ";
        for (char c: log_moves) cout << c << ' ';
        cout << '\n';
    }

    void print_graph(const map<string, vector<pair<string,char>>>& g) {
        cout << "\nGraph (node -> [node:move]):\n";
        for (auto &kv : g) {
            cout << kv.first << " -> ";
            for (auto &p : kv.second) {
                cout << "(" << p.first << ":" << p.second << ") ";
            }
            cout << '\n';
        }
    }

    void ascii_visualize_graph(const map<string, vector<pair<string,char>>>& g) {
        cout << "\nSimple ASCII Graph (linear):\n";
        string cur = "Start";
        for (auto &kv : g) {
            for (auto &p : kv.second) {
                cout << kv.first << " --[" << p.second << "]--> " << p.first << '\n';
            }
        }
        cout << '\n';
    }
};

/* ------------------------------
   WALL-BASED Maze: grid of 0/1
   - 0 = wall, 1 = free
   - Flood Fill (distance from goal)
   - A* or Dijkstra to extract shortest path
   - Visualiser prints grid, distances, and path overlay
   ------------------------------ */

struct GridMaze {
    int R, C;
    vector<vector<int>> grid; // 0 = wall, 1 = free
    pair<int,int> start, goal;

    GridMaze(int r=7,int c=11) : R(r), C(c) {
        grid.assign(R, vector<int>(C, 1));
        start = {0,0};
        goal  = {R-1, C-1};
    }

    // load example maze (0 = wall)
    void load_example() {
        vector<string> s = {
            "11111111111",
            "10000100001",
            "10110101111",
            "10100101001",
            "11110101101",
            "10000100001",
            "11111111111"
        };
        R = s.size();
        C = s[0].size();
        grid.assign(R, vector<int>(C,1));
        for (int i=0;i<R;i++) for (int j=0;j<C;j++) grid[i][j] = (s[i][j]=='1');
        start = {1,1};
        goal  = {5,9};
    }

    // optionally generate simple random obstacles (not guaranteed solvable)
    void randomize(double wall_prob=0.25) {
        std::mt19937 rng(std::random_device{}());
        std::uniform_real_distribution<> d(0,1);
        for (int i=0;i<R;i++) for (int j=0;j<C;j++) grid[i][j] = (d(rng) < wall_prob ? 0 : 1);
        // ensure start & goal free
        grid[start.first][start.second] = 1;
        grid[goal.first][goal.second] = 1;
    }

    // Flood fill (BFS) to compute dist from goal. walls are left as large number (INF).
    vector<vector<int>> flood_fill_distances() {
        const int INF = 1e9;
        vector<vector<int>> dist(R, vector<int>(C, INF));
        queue<pair<int,int>> q;
        auto [gx,gy] = goal;
        if (grid[gx][gy]==0) return dist; // unreachable
        dist[gx][gy] = 0;
        q.push(goal);
        int dirs[4][2] = {{1,0},{-1,0},{0,1},{0,-1}};
        while(!q.empty()) {
            auto [x,y] = q.front(); q.pop();
            for (auto &d : dirs) {
                int nx=x+d[0], ny=y+d[1];
                if (nx>=0 && nx<R && ny>=0 && ny<C && grid[nx][ny]==1) {
                    if (dist[nx][ny] > dist[x][y] + 1) {
                        dist[nx][ny] = dist[x][y] + 1;
                        q.push({nx,ny});
                    }
                }
            }
        }
        return dist;
    }

    // A* (Manhattan) to get a path from start to goal
    vector<pair<int,int>> astar_path() {
        struct Node {
            int f,g;
            int x,y;
            bool operator<(Node const& o) const { return f > o.f; } // for min-heap
        };
        auto heuristic = [&](int x,int y){ return abs(x-goal.first) + abs(y-goal.second); };
        vector<vector<int>> g(R, vector<int>(C, INT_MAX));
        vector<vector<pair<int,int>>> parent(R, vector<pair<int,int>>(C, {-1,-1}));
        priority_queue<Node> pq;
        if (grid[start.first][start.second]==0) return {};
        g[start.first][start.second] = 0;
        pq.push({heuristic(start.first,start.second), 0, start.first, start.second});
        int dirs[4][2] = {{1,0},{-1,0},{0,1},{0,-1}};
        while(!pq.empty()) {
            auto top = pq.top(); pq.pop();
            int x = top.x, y = top.y;
            if (x==goal.first && y==goal.second) break;
            for (auto &d : dirs) {
                int nx=x+d[0], ny=y+d[1];
                if (nx>=0 && nx<R && ny>=0 && ny<C && grid[nx][ny]==1) {
                    int ng = g[x][y] + 1;
                    if (ng < g[nx][ny]) {
                        g[nx][ny] = ng;
                        parent[nx][ny] = {x,y};
                        int f = ng + heuristic(nx,ny);
                        pq.push({f, ng, nx, ny});
                    }
                }
            }
        }
        // backtrack
        vector<pair<int,int>> path;
        auto cur = goal;
        if (parent[cur.first][cur.second].first==-1 && !(cur==start)) {
            if (cur!=start && g[cur.first][cur.second]==INT_MAX) return {}; // no path
        }
        while(!(cur==pair<int,int>{-1,-1})) {
            path.push_back(cur);
            if (cur==start) break;
            cur = parent[cur.first][cur.second];
            if (cur.first==-1) break;
        }
        reverse(path.begin(), path.end());
        return path;
    }

    void print_grid_with_path(const vector<pair<int,int>>& path) {
        vector<string> out(R, string(C,' '));
        for (int i=0;i<R;i++) for (int j=0;j<C;j++) out[i][j] = (grid[i][j]==1 ? '.' : '#');
        for (auto &p : path) {
            if (p==start) out[p.first][p.second] = 'S';
            else if (p==goal) out[p.first][p.second] = 'G';
            else out[p.first][p.second] = 'o';
        }
        cout << "\nGrid ('.' free, '#' wall, 'S' start, 'G' goal, 'o' path):\n";
        for (int i=0;i<R;i++) {
            for (int j=0;j<C;j++) cout << out[i][j];
            cout << '\n';
        }
    }

    void print_distance_map(const vector<vector<int>>& dist) {
        cout << "\nDistance map (INF represented as XX):\n";
        for (int i=0;i<R;i++) {
            for (int j=0;j<C;j++) {
                if (grid[i][j]==0) cout << " ##";
                else {
                    if (dist[i][j] >= 1000) cout << " XX";
                    else {
                        cout << setw(3) << dist[i][j];
                    }
                }
            }
            cout << '\n';
        }
    }
};

/* ------------------------------
   README / Architecture maker (text)
   ------------------------------ */

string generate_readme_text() {
    ostringstream oss;
    oss << "# RoboFest — Path Discovery & Mapping Simulator\n\n";
    oss << "This repository contains a C++ simulator for exploration & mapping algorithms used in RoboFest.\n\n";
    oss << "## What is included\n\n";
    oss << "- Line-based explorer (Left-hand rule) with path logging and graph generation\n";
    oss << "- Wall-based explorer using a 2D array (1 = free, 0 = wall). Flood Fill distance map + A* for optimal path extraction\n";
    oss << "- CLI ASCII visualiser\n\n";
    oss << "## Files\n\n";
    oss << "- `robofest_map_explore.cpp` : single-file simulator (this project)\n\n";
    oss << "## How to run\n\n";
    oss << "Compile:\n\n```\n g++ -std=c++17 -O2 robofest_map_explore.cpp -o robo\n```\n\nRun examples:\n\n```\n ./robo line\n ./robo wall\n```\n\n";
    oss << "## Architecture (conceptual)\n\n";
    oss << "```\n +---------------------------+\n | CLI / Frontend (you)      |\n +------------+--------------+\n              |\n              v\n +------------+--------------+\n | Mapping Module (this file)|   <-- Flood Fill, Grid map, Line logger\n +------------+--------------+\n | Exploration | Optimization|\n | - Left-hand | - A* / Dijkstra\n | - FloodFill | - Graph search\n +------------+--------------+\n              |\n              v\n +------------+--------------+\n | Visualiser / Exporter     |  <-- ASCII / JSON map export for UI\n +---------------------------+\n```\n\n";
    oss << "## Next steps (suggested)\n\n";
    oss << "1. Add GUI visualiser (web): export JSON map & path, build a small React or p5.js viewer.\n";
    oss << "2. Add learning algorithms (Q-learning) for long-term optimization.\n";
    oss << "3. Port mapping & control logic to embedded C++ for your robot.\n";
    return oss.str();
}

/* ------------------------------
   MAIN: CLI driver
   ------------------------------ */

int main(int argc, char** argv) {
    ios::sync_with_stdio(false);
    cin.tie(nullptr);

    string mode = "help";
    if (argc >= 2) mode = argv[1];

    if (mode == "line") {
        clr();
        cout << "*** LINE-BASED EXPLORATION (Left-hand rule) Simulator ***\n\n";
        // Example junctions: each set shows available directions (L,R,S,B)
        // We'll simulate a few typical junctions
        vector<set<char>> junctions = {
            {'L','S'}, {'R','S'}, {'L','R','S'}, {'S'}, {'R'}, {'S','R'}, {'L'}
        };
        LineExplorer le;
        le.explore(junctions);
        le.print_log();
        auto g = le.build_graph();
        le.print_graph(g);
        le.ascii_visualize_graph(g);
        cout << "\nExplanation:\n - Each junction's available options are simulated.\n - Left-hand rule preference order: L > S > R > B.\n\n";
        pause_for_enter();
    }
    else if (mode == "wall") {
        clr();
        cout << "*** WALL-BASED EXPLORATION (Grid) Simulator ***\n\n";
        GridMaze gm;
        if (argc >= 4) {
            int r = stoi(argv[2]), c = stoi(argv[3]);
            gm = GridMaze(r,c);
            gm.randomize(0.25);
            // set start/goal middle-ish
            gm.start = {1,1};
            gm.goal = {r-2, c-2};
        } else {
            gm.load_example();
        }
        cout << "Start: (" << gm.start.first << "," << gm.start.second << ")  Goal: (" << gm.goal.first << "," << gm.goal.second << ")\n";
        auto dist = gm.flood_fill_distances();
        gm.print_distance_map(dist);
        auto path = gm.astar_path();
        if (path.empty()) cout << "\nNo path found (A* returned empty). Try randomize with different seed/size.\n";
        else {
            cout << "\nA* path found with " << path.size() << " cells.\n";
            gm.print_grid_with_path(path);
        }
        pause_for_enter();
    }
    else if (mode=="help") {
        cout << "Usage: ./robo [mode]\nModes:\n  line         -> run line-based simulation\n  wall         -> run wall-based grid simulation (example map)\n  wall random R C -> random grid of size R x C\n\n";
    } else {
        cout << "Unknown mode. Use ./robo help\n";
    }

    // Optionally print README text for pasting into GitHub
    cout << "\n------ README snippet you can paste into your repo ------\n\n";
    cout << generate_readme_text() << "\n";
    cout << "--------------------------------------------------------\n";

    return 0;
}
