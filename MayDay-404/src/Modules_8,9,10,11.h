#pragma once
// Student3.h - Modules 8 to 11
#include "Common.h"
#include "Student1.h"
#include "Student2.h"

// Module 8 - Dijkstra

struct Route {
    int path[MAX_ROUTE_LEN];
    int length = 0;
    int totalCost = 0;
    bool found = false;
    Route() {
        for (int i = 0; i < MAX_ROUTE_LEN; i++)
            path[i] = -1;
    }
};

// Min-heap for Dijkstra.
class PathHeap {
private:
    struct Entry {
        int vertex;
        int dist;
    };
    Entry* data_;
    int capacity_, count_ = 0;
    void siftUp(int i);
    void siftDown(int i);
    PathHeap(const PathHeap&) = delete;
    PathHeap& operator=(const PathHeap&) = delete;

public:
    explicit PathHeap(int capacity);
    ~PathHeap() { delete[] data_; }
    void push(int vertex, int dist);
    bool pop(int& vertex, int& dist);  // false if empty
    bool isEmpty() const { return count_ == 0; }
};

class RouteFinder {
private:
    const SpaceGraph& graph_;
    static const int INF = 1000000000;  // Unreachable distance
    void runDijkstra(int source, int* dist, int* parent) const;
    Route buildRoute(int source, int target, const int* dist, const int* parent) const;
    RouteFinder(const RouteFinder&) = delete;
    RouteFinder& operator=(const RouteFinder&) = delete;

public:
    explicit RouteFinder(const SpaceGraph& g) : graph_(g) {}
    Route findFastestRoute(int sourceSector, int destinationRunway) const;
    Route findFastestRoute(const string& sourceName, const string& runwayName) const;
    Route findNearestRunway(int sourceSector, bool emergencyOnly) const;
    void printRoute(const Route& r) const;
    void printDijkstraTable(int sourceSector) const;
};

// Module 9 - Kruskal MST
struct MSTEdge {
    int a, b, w;
};

// Tracks connected groups.
class UnionFind {
private:
    int* parent_;
    int* rank_;
    int sets_;
    UnionFind(const UnionFind&) = delete;
    UnionFind& operator=(const UnionFind&) = delete;

public:
    explicit UnionFind(int n);
    ~UnionFind() {
        delete[] parent_;
        delete[] rank_;
    }
    int find(int x);
    bool unite(int a, int b);  // false if already connected
    int setCount() const { return sets_; }
};

class RadarMST {
private:
    const SpaceGraph& graph_;
    MSTEdge* mstEdges_ = nullptr;
    int mstCount_ = 0, totalCost_ = 0, components_ = 0;
    bool computed_ = false;
    static void mergeSort(MSTEdge* arr, MSTEdge* temp, int low, int high);
    RadarMST(const RadarMST&) = delete;
    RadarMST& operator=(const RadarMST&) = delete;

public:
    explicit RadarMST(const SpaceGraph& g) : graph_(g) {}
    ~RadarMST() { delete[] mstEdges_; }
    bool computeMST();  // true if the network is connected
    void displayMST() const;
    bool verifyConnectivity();  // Checks whether each MST edge is needed.
    int getTotalCost() const { return totalCost_; }
    int getEdgeCount() const { return mstCount_; }
};

// Module 11 - File persistence
// File formats (| separates fields, # starts a comment):
//   flights.txt   callsign|type|airline|origin|destination|pax|fuel|sector|runway|priority|arrivalTick
//   crew.txt      employeeID|name|role|assignedCallsign
//   airspace.txt  V|name|SECTOR/RUNWAY/EMERGENCY_RUNWAY/RESTRICTED     E|from|to|ticks
//   scenario.txt  E|tick|TYPE|callsign|type|airline|pax|fuel|sector|runway|threat
//                 M|tick|flightName|lastKnownSector|tickWindow|credThreshold
//   rules.txt     KEY=VALUE, WIN=text, LOSE=text
//   leaderboard.txt  #|CRO|Result|Cred|Ticks|Crash|Hijack|Breach|Date
struct LeaderEntry {
    int seq = 0;
    string cro, result;
    int cred = 0, ticks = 0, crashes = 0, hijacks = 0, breaches = 0;
    string date;
};

class LeaderBoard {
private:
    string leaderboardFile_;
    int loadEntries(LeaderEntry*& out) const;
    static bool ranksBefore(const LeaderEntry& a, const LeaderEntry& b);
    static int countDataLines(const string& filename);

public:
    explicit LeaderBoard(const string& leaderboardFile = "leaderboard.txt") : leaderboardFile_(leaderboardFile) {}
    void setFile(const string& f) { leaderboardFile_ = f; }

    // Loaders return -1 or false if opening fails.
    int loadFlights(const string& filename, Flight**& outFlights);  // Caller owns the flights.
    int loadCrew(const string& filename, Registration& reg);
    bool loadAirspace(const string& filename, SpaceGraph& graph);
    int loadScenario(const string& filename, ScenarioEvent*& outEvents);
    bool loadRules(const string& filename, Rules& rules);
    int loadTextLines(const string& filename, string*& lines);  // about.txt and gamemenu.txt

    bool saveResult(const string& commander, const string& result, int credibility,
                    int ticks, int crashes, int hijacks, int breaches);
    void displayLeaderboard() const;
};

// Module 10 - Game loop and UI

enum CmdResult {
    CMD_OK = 0,  // Action used
    CMD_WRONG = 1,  // Penalty, no action used
    CMD_NOCOST = 2  // No action or penalty
};

class GameEngine {
private:
    // File data
    string dataDir_ = "data/";
    Rules rules_;
    LeaderBoard board_;
    string* aboutLines_ = nullptr;
    int aboutCount_ = 0;
    string* menuLines_ = nullptr;
    int menuCount_ = 0;
    ScenarioEvent* scenario_ = nullptr;
    int scenarioCount_ = 0;

    // Game modules
    Registration* reg_ = nullptr;
    EmergencyLanding* dispatch_ = nullptr;
    CommandHistory* history_ = nullptr;
    BSTflight* bst_ = nullptr;
    AVLflight* avl_ = nullptr;
    SpaceGraph* graph_ = nullptr;
    RadarSweep* radar_ = nullptr;
    RouteFinder* router_ = nullptr;
    RadarMST* mst_ = nullptr;
    MissingFlight* missingHead_ = nullptr;

    // Game state
    string croName_, failureCause_;
    int tick_ = 1, actionsLeft_ = 0, credibility_ = 100;
    bool gameOver_ = false, won_ = false, quit_ = false, endTurnRequested_ = false;
    bool towerDegraded_ = false, towerBreachCounted_ = false;
    int flightsLanded_ = 0, emergenciesResolved_ = 0, crashes_ = 0, hijacks_ = 0, breaches_ = 0;

    GameEngine(const GameEngine&) = delete;
    GameEngine& operator=(const GameEngine&) = delete;

    // Setup and menus
    string pathFor(const string& file) const;
    void loadStaticFiles();
    void showRules();
    void showAbout();
    bool askCroName();
    void buildDefaultAirspace(SpaceGraph& g);
    void startNewGame();
    void buildSubsystems();
    void destroySubsystems();
    void loadInitialFlights();
    void playGame();
    void finishGame();

    // Simulation
    void spawnScheduledEvents();
    void spawnFromEvent(ScenarioEvent& e);
    void spawnMissing(const ScenarioEvent& e);
    void advanceTick();
    void moveFlights();
    void processEscalations();
    void checkMissingFlights();
    void recomputeCyberEffects();
    void replanFlight(Flight* f);

    // Helpers
    void adjustCred(int delta);
    void wrongCommand(const string& reason);
    void failGame(const string& cause);
    bool registerFlight(Flight* f);
    void retireFlight(Flight* f);
    void dispatchInsert(Flight* f);
    bool assignRoute(Flight* f, int runwayIdx, string& error);
    void landFlight(Flight* f);
    void crashFlight(Flight* f, const string& why);
    void assignPilot(Flight* f);
    int windowFor(int priority) const;
    int ticksRemaining(const Flight* f) const;
    int resolveSector(const string& text) const;
    int resolveRunway(const string& text) const;
    int pickFeasibleSector(int priority, int window) const;
    MissingFlight* findMissing(const string& name) const;

    // Screens
    void displayState() const;
    void displayRadar() const;
    void showGameMenu() const;

    // Menu commands
    void handleChoice(int choice);
    CmdResult cmdRegisterAircraft(int mode);  // 0 = [01], 1 = [04], 2 = [05]
    CmdResult cmdRegisterCrew();
    CmdResult cmdSearchFlight();
    CmdResult cmdProcessNext();
    CmdResult cmdClearFlight();
    CmdResult cmdReroute();
    CmdResult cmdIntercept();
    CmdResult cmdEscalate();
    CmdResult cmdCounterCyber();
    CmdResult cmdUndo();
    CmdResult cmdBfs();
    CmdResult cmdDfs();
    CmdResult cmdMissingSearch();
    CmdResult cmdFastestRoute();
    CmdResult cmdMst();
    void cmdDisplayAirspace() const;
    void cmdCompareTrees() const;
    void clearFlightCore(Flight* f, int runwayIdx, const char* snapshotAction);  // nullptr skips undo snapshot
    void settleThreat(Flight* f, int gain);

public:
    GameEngine() : board_("data/leaderboard.txt") {}
    ~GameEngine();
    void setDataDirectory(const string& dir) { dataDir_ = dir; }
    void run();
};
