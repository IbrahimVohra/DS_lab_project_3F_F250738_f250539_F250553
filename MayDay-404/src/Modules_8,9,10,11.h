#pragma once
#include "Common.h"
#include "Student1.h"
#include "Student2.h"


struct Route {
    int  path[MAX_ROUTE_LEN];   // sector numbers, starting sector first
    int  length = 0;            // how many sectors are in the path
    int  totalCost = 0;         // total travel time in ticks
    bool found = false;
    Route() { for (int i = 0; i < MAX_ROUTE_LEN; i++) path[i] = -1; }
};

// Min-heap of (vertex, distance) pairs. Dijkstra uses it to always pick the closest sector next.
class PathHeap {
private:
    struct Entry { int vertex; int dist; };
    Entry* storageData;
    int arrayCapacity, elementCount = 0;
    void siftUp(int i);
    void siftDown(int i);
    PathHeap(const PathHeap&) = delete;
    PathHeap& operator=(const PathHeap&) = delete;
public:
    PathHeap(int capacity);
    ~PathHeap() { delete[] storageData; }
    void push(int vertex, int dist);
    bool pop(int& vertex, int& dist);       // false if empty
    bool isEmpty() const { return elementCount == 0; }
};

class RouteFinder {
private:
    const SpaceGraph& airspaceGraph;
    static const int INF = 1000000000;      // "too far to ever reach"
    void  runDijkstra(int source, int* dist, int* parent) const;
    Route buildRoute(int source, int target, const int* dist, const int* parent) const;
    RouteFinder(const RouteFinder&) = delete;
    RouteFinder& operator=(const RouteFinder&) = delete;
public:
    RouteFinder(const SpaceGraph& g) : airspaceGraph(g) {}
    Route findFastestRoute(int sourceSector, int destinationRunway) const;
    Route findFastestRoute(const string& sourceName, const string& runwayName) const;
    Route findNearestRunway(int sourceSector, bool emergencyOnly) const;
    void  printRoute(const Route& r) const;
    void  printDijkstraTable(int sourceSector) const;       // shows distance and parent of every sector
};

// ===========================================================================
// MODULE 9 (Student 3) - Minimum Radar Coverage (Kruskal's algorithm)
// ===========================================================================
struct MSTEdge { int a, b, w; };

// "Which group is this sector in?" - used by Kruskal to avoid making loops
class UnionFind {
private:
    int* parentNodes;
    int* treeRanks;
    int  disjointSetCount;
    UnionFind(const UnionFind&) = delete;
    UnionFind& operator=(const UnionFind&) = delete;
public:
    UnionFind(int n);
    ~UnionFind() { delete[] parentNodes; delete[] treeRanks; }
    int  find(int x);
    bool unite(int a, int b);               // false if they were already in the same group
    int  setCount() const { return disjointSetCount; }
};

class RadarMST {
private:
    const SpaceGraph& airspaceGraph;
    MSTEdge* selectedMstEdges = nullptr;           // corridors chosen for the tree
    int  selectedMstEdgeCount = 0, mstTotalCost = 0, componentCount = 0;
    bool mstComputed = false;
    static void mergeSort(MSTEdge* arr, MSTEdge* temp, int low, int high);   // sorts edges by weight
    RadarMST(const RadarMST&) = delete;
    RadarMST& operator=(const RadarMST&) = delete;
public:
    RadarMST(const SpaceGraph& g) : airspaceGraph(g) {}
    ~RadarMST() { delete[] selectedMstEdges; }
    bool computeMST();                      // true if every sector ended up connected
    void displayMST() const;
    bool verifyConnectivity();              // shows that removing any chosen corridor splits the network
    int  getTotalCost() const { return mstTotalCost; }
    int  getEdgeCount() const { return selectedMstEdgeCount; }
};

// ===========================================================================
// MODULE 11 (Student 3) - File Persistence
// (declared before the GameEngine because the engine owns a LeaderBoard)
//
// File formats - fields are separated by '|', lines starting with '#' are comments:
//   flights.txt   callsign|type|airline|origin|destination|pax|fuel|sector|runway|priority|arrivalTick
//   crew.txt      employeeID|name|role|assignedCallsign
//   airspace.txt  V|name|SECTOR/RUNWAY/EMERGENCY_RUNWAY/RESTRICTED     E|from|to|ticks
//   scenario.txt  E|tick|TYPE|callsign|type|airline|pax|fuel|sector|runway|threat
//                 M|tick|flightName|lastKnownSector|tickWindow|credThreshold
//   rules.txt     KEY=VALUE, WIN=text, LOSE=text
//   leaderboard.txt  #|CRO|Result|Cred|Ticks|Crash|Hijack|Breach|Date   (new results are appended)
// ===========================================================================
struct LeaderEntry {
    int seq = 0;
    string cro, result;
    int cred = 0, ticks = 0, crashes = 0, hijacks = 0, breaches = 0;
    string date;
};

class LeaderBoard {
private:
    string leaderboardFilePath;
    int  loadEntries(LeaderEntry*& out) const;
    static bool ranksBefore(const LeaderEntry& a, const LeaderEntry& b);
    static int  countDataLines(const string& filename);
public:
    LeaderBoard(const string& leaderboardFile = "leaderboard.txt") : leaderboardFilePath(leaderboardFile) {}
    void setFile(const string& f) { leaderboardFilePath = f; }

    // loaders: they return -1 (or false) if the file can't be opened
    int  loadFlights(const string& filename, Flight**& outFlights);     // the caller registers and owns them
    int  loadCrew(const string& filename, Registration& reg);
    bool loadAirspace(const string& filename, SpaceGraph& graph);
    int  loadScenario(const string& filename, ScenarioEvent*& outEvents);
    bool loadRules(const string& filename, Rules& rules);
    int  loadTextLines(const string& filename, string*& lines);         // about.txt, gamemenu.txt

    bool saveResult(const string& commander, const string& result, int credibility,
                    int ticks, int crashes, int hijacks, int breaches);
    void displayLeaderboard() const;
};

// ===========================================================================
// MODULE 10 (Student 3) - Game Loop & UI
// Uses every other module through its public functions.
// The tick simulation, menus and escalation rules are in Student3.cpp.
// ===========================================================================

// What a menu command tells the turn loop when it finishes
enum CmdResult {
    CMD_OK = 0,         // it worked: the action is used up
    CMD_WRONG = 1,      // wrong command: -5 credibility, the action is NOT used up
    CMD_NOCOST = 2      // nothing happened, no penalty
};

class GameEngine {
private:
    // ---- loaded from the .txt files ----
    string        dataDirectory = "data/";
    Rules         gameRules;
    LeaderBoard   leaderboardManager;
    string*       aboutTextLines = nullptr;     int aboutLineCount = 0;
    string*       menuTextLines = nullptr;      int menuLineCount = 0;
    ScenarioEvent* scheduledEvents = nullptr;      int scheduledEventCount = 0;

    // ---- built fresh for every new game ----
    Registration*     crewRegistration = nullptr;        // Module 1 (Student 1)
    EmergencyLanding* emergencyLanding = nullptr;   // Module 2 (Student 1)
    CommandHistory*   commandHistory = nullptr;    // Module 3 (Student 1)
    BSTflight*        flightBst = nullptr;        // Module 4 (Student 2)
    AVLflight*        flightAvl = nullptr;        // Module 5 (Student 2)
    SpaceGraph*       airspaceGraph = nullptr;      // Module 6 (Student 2)
    RadarSweep*       radarSweep = nullptr;      // Module 7 (Student 2)
    RouteFinder*      routeFinder = nullptr;     // Module 8 (Student 3)
    RadarMST*         radarMst = nullptr;        // Module 9 (Student 3)
    MissingFlight*    missingFlightHead = nullptr;

    // ---- game state ----
    string commanderName, gameFailureCause;
    int  currentTick = 1, remainingActions = 0, credibilityScore = 100;
    bool gameOver = false, gameWon = false, quitRequested = false, turnEndRequested = false;
    bool towerDegraded = false, towerBreachCounted = false;
    int  landedFlightCount = 0, resolvedEmergencyCount = 0, crashCount = 0, hijackCount = 0, breachCount = 0;

    GameEngine(const GameEngine&) = delete;
    GameEngine& operator=(const GameEngine&) = delete;

    // ---- start-up and menus ----
    string pathFor(const string& file) const;
    void   loadStaticFiles();
    void   showRules();
    void   showAbout();
    bool   askCroName();
    void   buildDefaultAirspace(SpaceGraph& g);
    void   startNewGame();
    void   buildSubsystems();
    void   destroySubsystems();
    void   loadInitialFlights();
    void   playGame();
    void   finishGame();

    // ---- the simulation ----
    void spawnScheduledEvents();
    void spawnFromEvent(ScenarioEvent& e);
    void spawnMissing(const ScenarioEvent& e);
    void advanceTick();
    void moveFlights();
    void processEscalations();
    void checkMissingFlights();
    void recomputeCyberEffects();
    void replanFlight(Flight* f);

    // ---- helpers ----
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
    int  windowFor(int priority) const;
    int  ticksRemaining(const Flight* f) const;
    int  resolveSector(const string& text) const;
    int  resolveRunway(const string& text) const;
    int  pickFeasibleSector(int priority, int window) const;
    MissingFlight* findMissing(const string& name) const;

    // ---- screens ----
    void displayState() const;
    void displayRadar() const;
    void showGameMenu() const;

    // ---- the 24 menu commands ----
    void      handleChoice(int choice);
    CmdResult cmdRegisterAircraft(int mode);    // mode 0 = [01], 1 = [04], 2 = [05]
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
    void      cmdDisplayAirspace() const;
    void      cmdCompareTrees() const;
    void      clearFlightCore(Flight* f, int runwayIdx, const char* snapshotAction);   // null = no undo snapshot
    void      settleThreat(Flight* f, int gain);

public:
    GameEngine() : leaderboardManager("data/leaderboard.txt") {}
    ~GameEngine();
    void setDataDirectory(const string& dir) { dataDirectory = dir; }
    void run();                                 // the main menu loop
};
