// Student3.cpp
// STUDENT 3 - Modules 8, 9, 10 and 11 (Dijkstra, MST, game engine, file loading)
#include "Student3.h"

// ===========================================================================
// MODULE 8 (Student 3) - Fastest Intercept Route (Dijkstra)
// ===========================================================================

// ---- PathHeap: a small min-heap that always hands back the closest sector ----

PathHeap::PathHeap(int capacity) {
    arrayCapacity = (capacity < 4) ? 4 : capacity;
    storageData = new Entry[arrayCapacity];
}

void PathHeap::siftUp(int i) {
    while (i > 0) {
        int parent = (i - 1) / 2;
        if (storageData[i].dist >= storageData[parent].dist) break;
        Entry temp = storageData[i]; storageData[i] = storageData[parent]; storageData[parent] = temp;
        i = parent;
    }
}

void PathHeap::siftDown(int i) {
    while (true) {
        int left = 2 * i + 1, right = 2 * i + 2, smallest = i;
        if (left < elementCount && storageData[left].dist < storageData[smallest].dist) smallest = left;
        if (right < elementCount && storageData[right].dist < storageData[smallest].dist) smallest = right;
        if (smallest == i) break;
        Entry temp = storageData[i]; storageData[i] = storageData[smallest]; storageData[smallest] = temp;
        i = smallest;
    }
}

void PathHeap::push(int vertex, int dist) {
    if (elementCount == arrayCapacity) {                        // full: move everything into a bigger array
        Entry* bigger = new Entry[arrayCapacity * 2];
        for (int i = 0; i < elementCount; i++) bigger[i] = storageData[i];
        delete[] storageData;
        storageData = bigger;
        arrayCapacity *= 2;
    }
    storageData[elementCount].vertex = vertex;
    storageData[elementCount].dist = dist;
    siftUp(elementCount);
    elementCount++;
}

bool PathHeap::pop(int& vertex, int& dist) {
    if (elementCount == 0) return false;
    vertex = storageData[0].vertex;
    dist = storageData[0].dist;
    elementCount--;
    if (elementCount > 0) { storageData[0] = storageData[elementCount]; siftDown(0); }
    return true;
}

// ---- RouteFinder ----------------------------------------------------------------

// Fills dist[] (shortest time to every sector) and parent[] (which sector we came from)
void RouteFinder::runDijkstra(int source, int* dist, int* parent) const {
    int n = airspaceGraph.getSectorCount();
    bool done[MAX_SECTORS];
    for (int i = 0; i < n; i++) { dist[i] = INF; parent[i] = -1; done[i] = false; }
    if (source < 0 || source >= n) return;

    PathHeap heap(n * n + 4);        // we may push a sector more than once; old entries are skipped later
    dist[source] = 0;
    heap.push(source, 0);

    int u, d;
    while (heap.pop(u, d)) {
        if (done[u]) continue;                        // an outdated heap entry
        done[u] = true;
        if (airspaceGraph.isRunway(u) && u != source) continue;    // planes land on runways, they never fly through them
        for (const AdjNode* e = airspaceGraph.neighbors(u); e != nullptr; e = e->next) {
            int v = e->to;
            int w = airspaceGraph.getWeight(u, v);           // matrix lookup; -1 means the corridor is shut
            if (w <= 0 || done[v]) continue;
            if (dist[u] + w < dist[v]) {              // found a quicker way to v
                dist[v] = dist[u] + w;
                parent[v] = u;
                heap.push(v, dist[v]);
            }
        }
    }
}

// Follows the parent[] links backwards from the target to the source, then flips the order
Route RouteFinder::buildRoute(int source, int target, const int* dist, const int* parent) const {
    Route r;
    if (target < 0 || target >= airspaceGraph.getSectorCount() || dist[target] >= INF) return r;
    int backwards[MAX_ROUTE_LEN], length = 0;
    for (int v = target; v != -1 && length < MAX_ROUTE_LEN; v = parent[v]) backwards[length++] = v;
    if (backwards[length - 1] != source) return r;
    for (int i = 0; i < length; i++) r.path[i] = backwards[length - 1 - i];
    r.length = length;
    r.totalCost = dist[target];
    r.found = true;
    return r;
}

Route RouteFinder::findFastestRoute(int source, int destinationRunway) const {
    int n = airspaceGraph.getSectorCount();
    if (source < 0 || source >= n || destinationRunway < 0 || destinationRunway >= n) return Route();
    int dist[MAX_SECTORS], parent[MAX_SECTORS];
    runDijkstra(source, dist, parent);
    return buildRoute(source, destinationRunway, dist, parent);
}

Route RouteFinder::findFastestRoute(const string& sourceName, const string& runwayName) const {
    return findFastestRoute(airspaceGraph.findSector(sourceName), airspaceGraph.findSector(runwayName));
}

// Finds whichever runway (or emergency runway) is closest to the source sector
Route RouteFinder::findNearestRunway(int source, bool emergencyOnly) const {
    int n = airspaceGraph.getSectorCount();
    if (source < 0 || source >= n) return Route();
    int dist[MAX_SECTORS], parent[MAX_SECTORS];
    runDijkstra(source, dist, parent);
    int best = -1;
    for (int v = 0; v < n; v++) {
        bool candidate = emergencyOnly ? airspaceGraph.isEmergencyRunway(v) : airspaceGraph.isRunway(v);
        if (candidate && dist[v] < INF && (best == -1 || dist[v] < dist[best])) best = v;
    }
    return (best == -1) ? Route() : buildRoute(source, best, dist, parent);
}

void RouteFinder::printRoute(const Route& r) const {
    if (!r.found) { cout << "  No route available (destination unreachable).\n"; return; }
    cout << "  Route: ";
    for (int i = 0; i < r.length; i++)
        cout << airspaceGraph.getSectorName(r.path[i]) << (i + 1 < r.length ? " -> " : "");
    cout << "\n  Total travel time: " << r.totalCost << " tick(s) = " << r.totalCost * 30 << " simulated seconds\n";
}

void RouteFinder::printDijkstraTable(int source) const {
    int n = airspaceGraph.getSectorCount();
    if (source < 0 || source >= n) return;
    int dist[MAX_SECTORS], parent[MAX_SECTORS];
    runDijkstra(source, dist, parent);
    cout << "  Dijkstra table from " << airspaceGraph.getSectorName(source) << ":\n    "
         << padRight("VERTEX", 24) << padRight("DIST", 8) << "PARENT\n";
    for (int v = 0; v < n; v++)
        cout << "    " << padRight(airspaceGraph.getSectorName(v), 24) << padRight(dist[v] >= INF ? "INF" : to_string(dist[v]), 8)
             << (parent[v] == -1 ? string("-") : airspaceGraph.getSectorName(parent[v])) << "\n";
}

// ===========================================================================
// MODULE 9 (Student 3) - Minimum Radar Coverage (Kruskal)
// ===========================================================================

UnionFind::UnionFind(int n) : parentNodes(new int[n]), treeRanks(new int[n]), disjointSetCount(n) {
    for (int i = 0; i < n; i++) { parentNodes[i] = i; treeRanks[i] = 0; }     // everyone starts in their own group
}

int UnionFind::find(int x) {
    if (parentNodes[x] != x) parentNodes[x] = find(parentNodes[x]);     // shortcut the path while we are at it
    return parentNodes[x];
}

bool UnionFind::unite(int a, int b) {
    int rootA = find(a), rootB = find(b);
    if (rootA == rootB) return false;                       // already together: joining would make a loop
    if (treeRanks[rootA] < treeRanks[rootB]) { int t = rootA; rootA = rootB; rootB = t; }
    parentNodes[rootB] = rootA;                                 // hang the shorter tree under the taller one
    if (treeRanks[rootA] == treeRanks[rootB]) treeRanks[rootA]++;
    disjointSetCount--;
    return true;
}

// Merge sort on edge weight (we write our own instead of using a library sort)
void RadarMST::mergeSort(MSTEdge* arr, MSTEdge* temp, int low, int high) {
    if (high - low < 1) return;
    int middle = (low + high) / 2;
    mergeSort(arr, temp, low, middle);
    mergeSort(arr, temp, middle + 1, high);
    int i = low, j = middle + 1, k = low;
    while (i <= middle && j <= high) temp[k++] = (arr[j].w < arr[i].w) ? arr[j++] : arr[i++];
    while (i <= middle) temp[k++] = arr[i++];
    while (j <= high) temp[k++] = arr[j++];
    for (k = low; k <= high; k++) arr[k] = temp[k];
}

bool RadarMST::computeMST() {
    int n = airspaceGraph.getSectorCount();
    delete[] selectedMstEdges;
    selectedMstEdges = nullptr;
    selectedMstEdgeCount = 0;
    mstTotalCost = 0;
    mstComputed = true;
    if (n == 0) { componentCount = 0; return false; }

    // 1. collect every open corridor once
    MSTEdge* all = new MSTEdge[n * n];
    int edgeCount = 0;
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) {
            int w = airspaceGraph.getWeight(i, j);
            if (w > 0) { all[edgeCount].a = i; all[edgeCount].b = j; all[edgeCount].w = w; edgeCount++; }
        }

    // 2. sort them, cheapest first
    MSTEdge* temp = new MSTEdge[edgeCount > 0 ? edgeCount : 1];
    mergeSort(all, temp, 0, edgeCount - 1);

    // 3. take each corridor unless it would close a loop
    UnionFind groups(n);
    selectedMstEdges = new MSTEdge[n];
    for (int e = 0; e < edgeCount; e++)
        if (groups.unite(all[e].a, all[e].b)) {
            selectedMstEdges[selectedMstEdgeCount++] = all[e];
            mstTotalCost += all[e].w;
        }
    componentCount = groups.setCount();
    delete[] all;
    delete[] temp;
    return componentCount == 1;
}

void RadarMST::displayMST() const {
    if (!mstComputed) { cout << "  MST has not been computed yet.\n"; return; }
    cout << "  Kruskal MST - corridors that must carry radar relays:\n";
    for (int i = 0; i < selectedMstEdgeCount; i++)
        cout << "    " << padLeft(to_string(i + 1), 2) << ". " << padRight(airspaceGraph.getSectorName(selectedMstEdges[i].a), 22)
             << " <-> " << padRight(airspaceGraph.getSectorName(selectedMstEdges[i].b), 22) << selectedMstEdges[i].w << " tick(s)\n";
    cout << "  Total coverage cost: " << mstTotalCost << " ticks across " << selectedMstEdgeCount << " corridors.\n";
    if (componentCount > 1)
        cout << "  WARNING: network is split into " << componentCount << " parts - this is a spanning FOREST, not a tree.\n";
}

// Proof of minimality: take each chosen corridor out in turn and check the network falls apart
bool RadarMST::verifyConnectivity() {
    if (!mstComputed) computeMST();
    int n = airspaceGraph.getSectorCount();
    if (componentCount != 1) { cout << "  Network already disconnected - nothing to verify.\n"; return false; }
    bool everyEdgeNeeded = true;
    for (int skip = 0; skip < selectedMstEdgeCount; skip++) {
        UnionFind groups(n);
        for (int e = 0; e < selectedMstEdgeCount; e++)
            if (e != skip) groups.unite(selectedMstEdges[e].a, selectedMstEdges[e].b);
        bool splits = groups.setCount() > 1;
        cout << "    remove " << airspaceGraph.getSectorName(selectedMstEdges[skip].a) << " <-> " << airspaceGraph.getSectorName(selectedMstEdges[skip].b)
             << " : " << (splits ? "network DISCONNECTED (edge is required)" : "still connected (UNEXPECTED)") << "\n";
        if (!splits) everyEdgeNeeded = false;
    }
    cout << (everyEdgeNeeded ? "  VERIFIED: every MST edge is essential, so the tree is minimal.\n" : "  VERIFICATION FAILED.\n");
    return everyEdgeNeeded;
}

// ===========================================================================
// MODULE 10 (Student 3) - Game Loop & UI : start-up, simulation and screens
//
// What happens at the end of every turn (advanceTick):
//   1. every flight burns 1 fuel; cleared flights move along their route and may land
//   2. a flight with no fuel left crashes
//   3. emergency timers are checked (war, hijack, cyber, fuel, medical, weather, mechanical)
//      and routine flights that waited too long become fuel emergencies
//   4. missing-flight windows are checked
//   5. if that was the last tick the player wins, otherwise the next tick starts
//      and the flights scheduled for it appear
// ===========================================================================

// Threat groups from Table 5 (name, motive). Their time windows come from rules.txt.
static const char* HIJACKERS[3][2] = { {"Dart Jet", "Political"}, {"Overflow Jet", "Criminal"}, {"Dangling Jet", "Unknown"} };
static const char* CYBERS[3][2]    = { {"Phantom Root", "Radar Tampering"}, {"Leak Air", "Communication Jamming"},
                                       {"Crack Heap", "Control Tower Intrusion"} };

GameEngine::~GameEngine() {
    destroySubsystems();
    delete[] aboutTextLines;
    delete[] menuTextLines;
    delete[] scheduledEvents;
}

string GameEngine::pathFor(const string& file) const {
    string p = dataDirectory;
    if (!p.empty() && p[p.size() - 1] != '/' && p[p.size() - 1] != '\\') p += '/';
    return p + file;
}

// ---- reading the data files --------------------------------------------------

void GameEngine::loadStaticFiles() {
    leaderboardManager.setFile(pathFor("leaderboard.txt"));
    gameRules = Rules();                                       // start with the defaults...
    leaderboardManager.loadRules(pathFor("rules.txt"), gameRules);         // ...and let rules.txt override them if it is fine

    delete[] aboutTextLines;
    aboutTextLines = nullptr;
    aboutLineCount = leaderboardManager.loadTextLines(pathFor("about.txt"), aboutTextLines);
    delete[] menuTextLines;
    menuTextLines = nullptr;
    menuLineCount = leaderboardManager.loadTextLines(pathFor("gamemenu.txt"), menuTextLines);
    delete[] scheduledEvents;
    scheduledEvents = nullptr;
    scheduledEventCount = leaderboardManager.loadScenario(pathFor("scenario.txt"), scheduledEvents);
    if (scheduledEventCount < 0) scheduledEventCount = 0;
}

// A copy of Tables 3 and 4, used only if airspace.txt is missing or broken
void GameEngine::buildDefaultAirspace(SpaceGraph& g) {
    g.addSector("Control Tower", SK_SECTOR);      g.addSector("Air Segment", SK_SECTOR);
    g.addSector("Syntax Sector", SK_SECTOR);      g.addSector("Cache Fly", SK_SECTOR);
    g.addSector("Alpha Tree", SK_SECTOR);         g.addSector("Holding Pattern Delta", SK_SECTOR);
    g.addSector("Restricted Zone", SK_RESTRICTED);
    g.addSector("Runway 12", SK_EMERGENCY_RUNWAY); g.addSector("Runway 04", SK_RUNWAY);
    g.addSector("Runway 17", SK_RUNWAY);           g.addSector("Runway 09", SK_EMERGENCY_RUNWAY);
    g.addCorridor("Control Tower", "Runway 12", 2);     g.addCorridor("Control Tower", "Air Segment", 2);
    g.addCorridor("Control Tower", "Syntax Sector", 2); g.addCorridor("Control Tower", "Holding Pattern Delta", 1);
    g.addCorridor("Air Segment", "Runway 04", 1);       g.addCorridor("Air Segment", "Cache Fly", 1);
    g.addCorridor("Cache Fly", "Runway 09", 1);         g.addCorridor("Syntax Sector", "Runway 17", 1);
    g.addCorridor("Syntax Sector", "Alpha Tree", 2);    g.addCorridor("Holding Pattern Delta", "Alpha Tree", 3);
    g.addCorridor("Alpha Tree", "Restricted Zone", 2);
}

// ---- main menu ----------------------------------------------------------------

void GameEngine::showRules() {
    cout << "\n==================== RULES ====================\n"
         << " Max ticks           : " << gameRules.maxTicks << " (each tick = 30 simulated seconds)\n"
         << " Starting credibility: " << gameRules.startCred << "  (cap " << gameRules.maxCred << ")\n"
         << " Actions per turn    : " << gameRules.actionsPerTurn << "\n"
         << " Wrong command       : -" << gameRules.penWrong << " credibility\n"
         << " WIN:\n";
    for (int i = 0; i < gameRules.winCount; i++) cout << "   - " << gameRules.winText[i] << "\n";
    cout << " LOSE:\n";
    for (int i = 0; i < gameRules.loseCount; i++) cout << "   - " << gameRules.loseText[i] << "\n";
    cout << " Emergency windows (ticks): War " << gameRules.warWindow << ", Hijack " << gameRules.hijackWindow
         << ", Cyber " << gameRules.cyberCorridorTicks << "/" << gameRules.cyberTowerTicks << ", Fuel " << gameRules.fuelWindow
         << ", Medical " << gameRules.medicalWindow << ", Weather " << gameRules.weatherWindow
         << ", Mechanical " << gameRules.mechanicalWindow << ", Normal->Fuel " << gameRules.normalWindow << "\n"
         << " Rewards  : landing +" << gameRules.gainLanding << ", hijack +" << gameRules.gainHijack << ", cyber +" << gameRules.gainCyber
         << ", war +" << gameRules.gainWar << ", missing located +" << gameRules.gainMissing << "\n"
         << " Penalties: crash -" << gameRules.penCrash << ", emergency on runway 04/17 -" << gameRules.penWrongRunway
         << ", failed hijack -" << gameRules.penFailHijack << ", failed cyber -" << gameRules.penFailCyber << "\n"
         << "================================================\n";
}

void GameEngine::showAbout() {
    cout << "\n==================== ABOUT ====================\n";
    if (aboutLineCount > 0) for (int i = 0; i < aboutLineCount; i++) cout << aboutTextLines[i] << "\n";
    else cout << " MayDay-404 - Real-Time Console Aviation Simulator\n CL2001 Data Structures semester project (about.txt not found).\n";
    cout << "================================================\n";
}

void GameEngine::run() {
    loadStaticFiles();
    while (!quitRequested && !inputClosed()) {
        cout << "\n============================================================\n"
             << "                  MAYDAY-404  MAIN MENU\n"
             << "============================================================\n"
             << "[1] New Game\n[2] View Leaderboard\n[3] About\n[4] Rules\n[5] Exit\n"
             << "============================================================\n";
        int choice;
        int status = readInputInt("Choice: ", choice);
        if (status == -1) break;
        if (status == 0) { cout << "  Invalid input. Please enter a number from 1 to 5.\n"; continue; }
        switch (choice) {
            case 1: startNewGame(); break;
            case 2: leaderboardManager.setFile(pathFor("leaderboard.txt")); leaderboardManager.displayLeaderboard(); break;
            case 3: showAbout(); break;
            case 4: showRules(); break;
            case 5: cout << "Goodbye, CRO. Safe skies!\n"; return;
            default: cout << "  Invalid choice. Please enter a number from 1 to 5.\n";
        }
    }
}

// ---- starting and ending a game ----------------------------------------------------

// The CRO name must not be empty and must not contain spaces ('_' or '.' instead)
bool GameEngine::askCroName() {
    for (int attempt = 0; attempt < 5; attempt++) {
        string name;
        if (!readInputLine("Enter CRO name (use _ or . instead of spaces): ", name)) return false;
        if (name.empty())                    { cout << "  Name cannot be empty.\n"; continue; }
        if (name.find(' ') != string::npos)  { cout << "  Spaces are not allowed - use underscore (_) or dot (.) instead.\n"; continue; }
        if (name.find('|') != string::npos)  { cout << "  The '|' character is not allowed.\n"; continue; }
        if (name.size() > 20)                { cout << "  Name too long (max 20 characters).\n"; continue; }
        commanderName = name;
        return true;
    }
    cout << "  Too many invalid names. Returning to main menu.\n";
    return false;
}

// Creates every module object for a fresh game
void GameEngine::buildSubsystems() {
    destroySubsystems();
    crewRegistration = new Registration();
    emergencyLanding = new EmergencyLanding();
    commandHistory = new CommandHistory();
    flightBst = new BSTflight();
    flightAvl = new AVLflight();
    airspaceGraph = new SpaceGraph();
    if (!leaderboardManager.loadAirspace(pathFor("airspace.txt"), *airspaceGraph)) {
        cout << "  Using the built-in default airspace.\n";
        delete airspaceGraph;
        airspaceGraph = new SpaceGraph();
        buildDefaultAirspace(*airspaceGraph);
    }
    if (!airspaceGraph->validateNetwork(false)) cout << "  [warning] airspace network breaks a rule of section 4.3.1 (see option 16).\n";
    radarSweep = new RadarSweep(*airspaceGraph);
    routeFinder = new RouteFinder(*airspaceGraph);
    radarMst = new RadarMST(*airspaceGraph);
    leaderboardManager.loadCrew(pathFor("crew.txt"), *crewRegistration);
}

void GameEngine::destroySubsystems() {
    while (missingFlightHead != nullptr) { MissingFlight* next = missingFlightHead->next; delete missingFlightHead; missingFlightHead = next; }
    delete radarMst;      radarMst = nullptr;
    delete routeFinder;   routeFinder = nullptr;
    delete radarSweep;    radarSweep = nullptr;
    delete airspaceGraph;    airspaceGraph = nullptr;
    delete flightAvl;      flightAvl = nullptr;          // the trees only point at flights, so they go first
    delete flightBst;      flightBst = nullptr;
    delete emergencyLanding; emergencyLanding = nullptr;
    delete commandHistory;  commandHistory = nullptr;
    delete crewRegistration;      crewRegistration = nullptr;          // the registry owns the flights and frees them
}

void GameEngine::startNewGame() {
    loadStaticFiles();                         // a new game re-reads rules, about and the scenario
    if (!askCroName()) return;
    buildSubsystems();
    for (int i = 0; i < scheduledEventCount; i++) scheduledEvents[i].done = false;
    currentTick = 1;
    remainingActions = 0;
    credibilityScore = gameRules.startCred;
    gameOver = gameWon = quitRequested = turnEndRequested = towerDegraded = towerBreachCounted = false;
    gameFailureCause = "";
    landedFlightCount = resolvedEmergencyCount = crashCount = hijackCount = breachCount = 0;
    loadInitialFlights();
    cout << "\nLoading scenario... " << crewRegistration->getFlightCount() << " flights active. "
         << gameRules.maxTicks << " ticks to survive.\n";
    playGame();
    finishGame();
    destroySubsystems();
    quitRequested = false;                             // leaving a game only takes us back to the main menu
}

void GameEngine::loadInitialFlights() {
    Flight** list = nullptr;
    int n = leaderboardManager.loadFlights(pathFor("flights.txt"), list);
    for (int i = 0; i < n; i++) {
        Flight* f = list[i];
        int sector = airspaceGraph->findSector(f->currentSector);
        if (sector < 0 || airspaceGraph->getSectorKind(sector) != SK_SECTOR) f->currentSector = "Control Tower";
        int runway = airspaceGraph->findSector(f->assignedRunway);
        if (runway < 0 || !airspaceGraph->isRunway(runway)) f->assignedRunway = "";
        f->arrivalTick = currentTick;
        f->emergencyStartTick = currentTick;
        string pilot;
        if (crewRegistration->getPilotFor(f->callsign, pilot)) f->pilotName = pilot; else assignPilot(f);
        if (!registerFlight(f)) cout << "  [warning] duplicate callsign skipped while loading flights.\n";
    }
    delete[] list;                             // only the pointer array: the flights now belong to the registry
}

void GameEngine::finishGame() {
    bool win = gameWon && !quitRequested;
    if (quitRequested && gameFailureCause.empty()) gameFailureCause = "Exited to main menu";
    if (win) currentTick = gameRules.maxTicks;
    cout << "\n============================================================\n"
         << "|                      MISSION REPORT                      |\n"
         << "============================================================\n"
         << "  CRO              : " << commanderName << "\n"
         << "  Result           : " << (win ? "WIN - all ticks survived" : "LOSE") << "\n";
    if (!win) cout << "  Failure cause    : " << gameFailureCause << "\n";
    cout << "  Final credibility: " << credibilityScore << "\n"
         << "  Ticks played     : " << currentTick << " / " << gameRules.maxTicks << "\n"
         << "  Flights landed   : " << landedFlightCount << "\n"
         << "  Emergencies solved: " << resolvedEmergencyCount << "\n"
         << "  Crashes/Hijacks/Breaches: " << crashCount << " / " << hijackCount << " / " << breachCount << "\n"
         << "============================================================\n";
    if (leaderboardManager.saveResult(commanderName, win ? "WIN" : "LOSE", credibilityScore, currentTick, crashCount, hijackCount, breachCount))
        cout << "  Result appended to leaderboard.\n";
    cout << "  Returning to main menu...\n";
}

// ---- small helpers used everywhere ---------------------------------------------------

// Changes credibility (never above the cap). Reaching zero ends the game.
void GameEngine::adjustCred(int delta) {
    credibilityScore += delta;
    if (credibilityScore > gameRules.maxCred) credibilityScore = gameRules.maxCred;
    if (credibilityScore <= 0) {
        credibilityScore = 0;
        failGame("Credibility reached zero");
    }
}

// -5 credibility (-10 while the tower is degraded)
void GameEngine::wrongCommand(const string& reason) {
    int penalty = gameRules.penWrong + (towerDegraded ? gameRules.penTowerExtra : 0);
    cout << "  [WRONG COMMAND] " << reason << "  Credibility -" << penalty << "\n";
    if (commandHistory) commandHistory->logCommand(currentTick, "WRONG", "", reason);
    adjustCred(-penalty);
}

void GameEngine::failGame(const string& cause) {
    if (gameOver) return;
    gameOver = true;
    gameWon = false;
    gameFailureCause = cause;
    cout << "\n  *** MISSION FAILED: " << cause << " ***\n";
}

// Adds a new flight everywhere it needs to be: registry + hash, BST, AVL, queue or heap
bool GameEngine::registerFlight(Flight* f) {
    if (!crewRegistration->addFlight(f)) { delete f; return false; }    // duplicate callsign or table full
    flightBst->insert(f);
    flightAvl->insert(f);
    dispatchInsert(f);
    return true;
}

// Only flights that are still waiting for clearance sit in the queue/heap
void GameEngine::dispatchInsert(Flight* f) {
    if (f->status == FS_HOLDING) emergencyLanding->insertByPriority(f);
}

// Removes a flight from everything. The registry goes last because it deletes the Flight itself.
void GameEngine::retireFlight(Flight* f) {
    string callsign = f->callsign;
    emergencyLanding->removeFlight(f);
    flightBst->remove(callsign);
    flightAvl->remove(callsign);
    crewRegistration->removeFlight(callsign);
}

// Works out the fastest route to a runway and stores it in the flight
bool GameEngine::assignRoute(Flight* f, int runwayIdx, string& error) {
    int source = airspaceGraph->findSector(f->currentSector);
    if (source < 0) { error = "flight is in an unknown sector"; return false; }
    Route r = routeFinder->findFastestRoute(source, runwayIdx);
    if (!r.found || r.length < 2) {
        error = "no open corridor path from " + f->currentSector + " to " + airspaceGraph->getSectorName(runwayIdx);
        return false;
    }
    for (int i = 0; i < MAX_ROUTE_LEN; i++) f->route[i] = (i < r.length) ? r.path[i] : -1;
    f->routeLen = r.length;
    f->routeIdx = 0;
    f->hopTicksLeft = airspaceGraph->getWeight(r.path[0], r.path[1]);
    f->assignedRunway = airspaceGraph->getSectorName(runwayIdx);
    f->status = FS_CLEARED;
    return true;
}

void GameEngine::landFlight(Flight* f) {
    string callsign = f->callsign, runway = f->assignedRunway;
    int runwayIdx = airspaceGraph->findSector(runway);
    bool wasEmergency = f->priorityLevel >= PR_FUEL && f->priorityLevel <= PR_MECHANICAL;
    cout << "  " << callsign << " landed safely on " << runway << ". LANDED.\n";
    if (wasEmergency) {
        resolvedEmergencyCount++;
        if (!airspaceGraph->isEmergencyRunway(runwayIdx)) {
            cout << "  Emergency landing on a non-emergency runway! Credibility -" << gameRules.penWrongRunway << "\n";
            adjustCred(-gameRules.penWrongRunway);
        }
    }
    landedFlightCount++;
    int before = credibilityScore;
    adjustCred(gameRules.gainLanding);
    cout << "  Credibility +" << (credibilityScore - before) << " -> " << credibilityScore << "\n";
    commandHistory->logCommand(currentTick, "LANDED", callsign, "on " + runway);
    retireFlight(f);                           // f is gone after this line
}

void GameEngine::crashFlight(Flight* f, const string& why) {
    cout << "\n  *** SQUAWK 7700 *** " << f->callsign << " CRASHED (" << why << ")\n";
    crashCount++;
    commandHistory->logCommand(currentTick, "CRASH", f->callsign, why);
    adjustCred(-gameRules.penCrash);
    failGame("Crash: " + f->callsign + " (" + why + ")");
}

// Gives the flight its own pilot from crew.txt, or a random one from the pilot pool
void GameEngine::assignPilot(Flight* f) {
    string name;
    int pilots = crewRegistration->countPilots();
    if (pilots > 0 && crewRegistration->getCrewNameAt(randomInt(0, pilots - 1), name, true)) f->pilotName = name;
    else f->pilotName = "Capt. Unknown";
}

// How many ticks the player gets for each kind of emergency
int GameEngine::windowFor(int priority) const {
    switch (priority) {
        case PR_WAR: return gameRules.warWindow;
        case PR_HIJACK: return gameRules.hijackWindow;
        case PR_CYBER: return gameRules.cyberCorridorTicks;
        case PR_FUEL: return gameRules.fuelWindow;
        case PR_MEDICAL: return gameRules.medicalWindow;
        case PR_WEATHER: return gameRules.weatherWindow;
        case PR_MECHANICAL: return gameRules.mechanicalWindow;
        default: return gameRules.normalWindow;
    }
}

int GameEngine::ticksRemaining(const Flight* f) const {
    return windowFor(f->priorityLevel) - (currentTick - f->emergencyStartTick);
}

// Accepts a sector number ("3") or name ("alpha_tree" / "Alpha Tree"). -1 if it doesn't exist.
int GameEngine::resolveSector(const string& text) const {
    string t = trim(text);
    int index;
    if (toInt(t, index)) return (index >= 0 && index < airspaceGraph->getSectorCount()) ? index : -1;
    return airspaceGraph->findSector(replaceChar(t, '_', ' '));
}

// Accepts "17" or "Runway 17". -1 if it isn't a runway.
int GameEngine::resolveRunway(const string& text) const {
    string t = replaceChar(trim(text), '_', ' ');
    int number;
    if (toInt(t, number) && number >= 0 && number <= 99) t = "Runway " + twoDigits(number);
    int index = airspaceGraph->findSector(t);
    return (index >= 0 && airspaceGraph->isRunway(index)) ? index : -1;
}

// Picks a random sector from which an emergency runway can be reached in time
int GameEngine::pickFeasibleSector(int priority, int window) const {
    int n = airspaceGraph->getSectorCount();
    for (int tries = 0; tries < 40; tries++) {
        int s = randomInt(0, n - 1);
        if (airspaceGraph->getSectorKind(s) != SK_SECTOR) continue;
        if (priority == PR_NORMAL || priority == PR_HIJACK || priority == PR_CYBER) return s;
        Route r = routeFinder->findNearestRunway(s, true);
        if (r.found && r.totalCost <= window - 1) return s;
    }
    int tower = airspaceGraph->findSector("Control Tower");
    return tower >= 0 ? tower : 0;
}

MissingFlight* GameEngine::findMissing(const string& name) const {
    for (MissingFlight* m = missingFlightHead; m != nullptr; m = m->next)
        if (equalsIgnoreCase(m->name, name)) return m;
    return nullptr;
}

// ---- spawning flights from scenario.txt ----------------------------------------------

void GameEngine::spawnScheduledEvents() {
    bool headerShown = false;
    for (int i = 0; i < scheduledEventCount; i++) {
        if (scheduledEvents[i].done || scheduledEvents[i].tick > currentTick) continue;
        if (!headerShown) { cout << "\n  --- Incoming traffic, tick " << currentTick << " ---\n"; headerShown = true; }
        scheduledEvents[i].done = true;
        spawnFromEvent(scheduledEvents[i]);
        if (gameOver) return;
    }
}

// A missing flight goes to its own list, not the registry (it is off radar)
void GameEngine::spawnMissing(const ScenarioEvent& e) {
    MissingFlight* m = new MissingFlight();
    m->name = e.callsign;
    int sector = resolveSector(e.sector);
    m->lastKnownSector = (sector >= 0) ? airspaceGraph->getSectorName(sector) : string("Control Tower");
    m->tickWindow = e.fuel;
    m->credThreshold = e.passengers;
    m->spawnTick = currentTick;
    m->next = missingFlightHead;
    missingFlightHead = m;
    cout << "  *** SQUAWK 7600 *** " << m->name << " has gone silent. Last known sector: " << m->lastKnownSector << "\n"
         << "  MISSING FLIGHT | search window: " << m->tickWindow << " ticks | option [19] needs credibility >= "
         << m->credThreshold << "\n";
}

void GameEngine::spawnFromEvent(ScenarioEvent& e) {
    if (e.type == "MISSING") { spawnMissing(e); return; }

    int priority = PR_NORMAL;
    if (e.type == "FUEL") priority = PR_FUEL;
    else if (e.type == "MEDICAL") priority = PR_MEDICAL;
    else if (e.type == "WEATHER") priority = PR_WEATHER;
    else if (e.type == "MECHANICAL") priority = PR_MECHANICAL;
    else if (e.type == "HIJACK") priority = PR_HIJACK;
    else if (e.type == "CYBER") priority = PR_CYBER;
    else if (e.type == "WAR") priority = PR_WAR;

    if (crewRegistration->findFlight(e.callsign) != nullptr) {
        cout << "  [warning] scenario callsign " << e.callsign << " already active - event skipped.\n";
        return;
    }

    Flight* f = new Flight();
    f->callsign = e.callsign;
    f->aircraftType = e.aircraftType;
    f->airline = e.airline;
    f->origin = "Unknown";
    f->destination = "BitLand";
    f->passengerCount = e.passengers;
    f->fuelRemaining = e.fuel;
    f->priorityLevel = priority;
    f->arrivalTick = currentTick;
    f->emergencyStartTick = currentTick;

    // sector: the one named in the file, or a random one ('*'); war aircraft start in the Restricted Zone
    int sector = (e.sector == "*" || e.sector == "-") ? -1 : resolveSector(e.sector);
    if (sector < 0) {
        if (priority == PR_WAR) sector = airspaceGraph->findSector("Restricted Zone");
        if (sector < 0) sector = pickFeasibleSector(priority, windowFor(priority));
    }
    f->currentSector = airspaceGraph->getSectorName(sector);

    // runway: the one named in the file, otherwise the nearest one
    int runway = resolveRunway(e.runway);
    if (runway < 0) {
        Route r = routeFinder->findNearestRunway(sector, priority != PR_NORMAL);
        if (!r.found) r = routeFinder->findNearestRunway(sector, false);
        if (r.found) runway = r.path[r.length - 1];
    }
    f->assignedRunway = (runway >= 0) ? airspaceGraph->getSectorName(runway) : string("");

    // who is behind the hijack / cyber attack / war event
    int pick = randomInt(0, 2);
    bool randomThreat = (e.threat == "*" || e.threat == "-");
    if (priority == PR_HIJACK)
        f->threatName = randomThreat ? string(HIJACKERS[pick][0]) + " (" + HIJACKERS[pick][1] + " motive)" : e.threat;
    if (priority == PR_CYBER)
        f->threatName = randomThreat ? string(CYBERS[pick][0]) + " (" + CYBERS[pick][1] + ")" : e.threat;
    if (priority == PR_WAR)
        f->threatName = randomThreat ? string("NullAir hostile") : e.threat;

    // a cyber attack hits one inner corridor (both ends are plain sectors)
    if (priority == PR_CYBER) {
        int endA[64], endB[64], options = 0, n = airspaceGraph->getSectorCount();
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n && options < 64; j++)
                if (airspaceGraph->getSectorKind(i) == SK_SECTOR && airspaceGraph->getSectorKind(j) == SK_SECTOR && airspaceGraph->getRawWeight(i, j) > 0) {
                    endA[options] = i;
                    endB[options] = j;
                    options++;
                }
        if (options > 0) {
            int chosen = randomInt(0, options - 1);
            f->corridorA = endA[chosen];
            f->corridorB = endB[chosen];
        }
    }
    assignPilot(f);

    // copy what the announcement needs, because registerFlight may delete f
    string callsign = f->callsign, type = f->aircraftType, sectorName = f->currentSector;
    string threat = f->threatName, pilot = f->pilotName;
    int a = f->corridorA, b = f->corridorB;
    if (!registerFlight(f)) return;

    switch (priority) {
        case PR_HIJACK:
            cout << "  *** MAYDAY MAYDAY MAYDAY ***\n  " << callsign << ": \"Mayday, Mayday, Mayday, this is " << callsign
                 << ", suspected hijack, squawking 7500. Request immediate assistance.\"\n  THREAT: " << threat
                 << " | PRIORITY: HIJACK (Level 2) | WINDOW: " << gameRules.hijackWindow << " ticks | Sector: " << sectorName << "\n";
            break;
        case PR_WAR:
            cout << "  *** CHECK SIX *** Bandit confirmed: " << callsign << " (" << type << ", pilot " << pilot << ") entering "
                 << sectorName << ".\n  PRIORITY: WAR (Level 1) | WINDOW: " << gameRules.warWindow
                 << " ticks | use [07] clear or [09] intercept\n";
            break;
        case PR_CYBER:
            cout << "  *** CYBER ALERT *** " << threat << " is attacking " << callsign << "'s link.\n  Corridor "
                 << (a >= 0 ? airspaceGraph->getSectorName(a) + " <-> " + airspaceGraph->getSectorName(b) : string("(none)"))
                 << " is DEGRADED. Counter with [11] within " << gameRules.cyberCorridorTicks
                 << " ticks or it is disabled; tower falls at " << gameRules.cyberTowerTicks << ".\n";
            break;
        case PR_FUEL:
            cout << "  *** PAN-PAN PAN-PAN PAN-PAN *** " << callsign << ": \"Bingo fuel, request immediate landing.\" ("
                 << sectorName << ") WINDOW: " << gameRules.fuelWindow << " ticks\n";
            break;
        case PR_MEDICAL:
            cout << "  *** MAYDAY MAYDAY MAYDAY *** " << callsign << ": \"Onboard medical emergency, " << type << " in "
                 << sectorName << ".\" WINDOW: " << gameRules.medicalWindow << " ticks\n";
            break;
        case PR_WEATHER:
            cout << "  *** PAN-PAN PAN-PAN PAN-PAN *** " << callsign << ": \"Weather diversion needed, " << sectorName
                 << ".\" Reroute with [08] within " << gameRules.weatherWindow << " ticks\n";
            break;
        case PR_MECHANICAL:
            cout << "  *** SQUAWK 7700 *** " << callsign << ": \"Engine failure in " << sectorName << ".\" WINDOW: "
                 << gameRules.mechanicalWindow << " ticks\n";
            break;
        default:
            cout << "  " << callsign << " (" << type << ") enters airspace at " << sectorName << ", routine arrival.\n";
    }
}

// ---- the tick: everything that happens by itself after the player's turn ----------------

void GameEngine::advanceTick() {
    cout << "\n[End of turn - simulation advancing]\nTICK " << (currentTick + 1 > gameRules.maxTicks ? currentTick : currentTick + 1)
         << " / " << gameRules.maxTicks << "\nSimulation advance:\n";
    moveFlights();
    if (!gameOver) processEscalations();
    if (!gameOver) checkMissingFlights();
    if (gameOver) return;
    if (currentTick >= gameRules.maxTicks) {            // that was the last tick and we are still alive
        gameWon = true;
        gameOver = true;
        return;
    }
    currentTick++;
    spawnScheduledEvents();
}

// A corridor on the route got shut by a cyber attack: find a new way, or go back to holding
void GameEngine::replanFlight(Flight* f) {
    string error;
    int runway = airspaceGraph->findSector(f->assignedRunway);
    if (runway >= 0 && assignRoute(f, runway, error)) {
        cout << "  " << f->callsign << " re-vectored: corridor closed, new route to " << f->assignedRunway << ".\n";
        return;
    }
    int source = airspaceGraph->findSector(f->currentSector);
    Route r = routeFinder->findNearestRunway(source, false);
    if (r.found && assignRoute(f, r.path[r.length - 1], error)) {
        cout << "  " << f->callsign << " diverted to " << f->assignedRunway << ".\n";
        return;
    }
    f->status = FS_HOLDING;                    // nowhere to go: back into the waiting line
    f->routeLen = 0;
    f->routeIdx = 0;
    dispatchInsert(f);
    cout << "  " << f->callsign << ": no open route - entering Holding Pattern.\n";
}

// Step 1 and 2 of the tick: fuel, movement, landings, fuel crashes
void GameEngine::moveFlights() {
    int n = crewRegistration->getFlightCount();
    if (n == 0) { cout << "  (no active flights)\n"; return; }

    // copy the flights into an array first, because landing removes them from the registry list
    Flight** flights = new Flight*[n];
    int* oldFuel = new int[n];
    int count = 0;
    for (Flight* f = crewRegistration->head(); f != nullptr && count < n; f = f->next) {
        flights[count] = f;
        oldFuel[count] = f->fuelRemaining;
        count++;
    }

    crewRegistration->updateAllFlights();                  // everyone burns 1 fuel (Module 1)

    for (int i = 0; i < count; i++) {
        Flight* f = flights[i];
        cout << "  " << f->callsign << " fuel " << twoDigits(oldFuel[i]) << " -> " << twoDigits(f->fuelRemaining) << "\n";
        if (f->status != FS_CLEARED) continue;

        for (int s = f->routeIdx; s < f->routeLen - 1; s++)       // did a cyber attack shut a corridor ahead?
            if (airspaceGraph->getWeight(f->route[s], f->route[s + 1]) < 0) { replanFlight(f); break; }
        if (f->status != FS_CLEARED) continue;

        f->hopTicksLeft--;
        if (f->hopTicksLeft <= 0) {            // finished this corridor: arrive in the next sector
            string from = airspaceGraph->getSectorName(f->route[f->routeIdx]);
            f->routeIdx++;
            f->currentSector = airspaceGraph->getSectorName(f->route[f->routeIdx]);
            cout << "  " << f->callsign << " traversed " << from << " -> " << f->currentSector << ".\n";
            if (f->routeIdx >= f->routeLen - 1) { landFlight(f); flights[i] = nullptr; continue; }
            f->hopTicksLeft = airspaceGraph->getWeight(f->route[f->routeIdx], f->route[f->routeIdx + 1]);
        }
    }
    for (int i = 0; i < count && !gameOver; i++)               // no fuel left and not landed = crash
        if (flights[i] != nullptr && flights[i]->fuelRemaining <= 0) crashFlight(flights[i], "out of fuel");
    delete[] flights;
    delete[] oldFuel;
}

// Step 3 of the tick: has any emergency run out of time?
void GameEngine::processEscalations() {
    int n = crewRegistration->getFlightCount();
    if (n == 0) return;
    Flight** flights = new Flight*[n];
    int count = 0;
    for (Flight* f = crewRegistration->head(); f != nullptr && count < n; f = f->next) flights[count++] = f;

    for (int i = 0; i < count && !gameOver; i++) {
        Flight* f = flights[i];
        int elapsed = currentTick - f->emergencyStartTick + 1;        // turns the player has had so far
        switch (f->priorityLevel) {
            case PR_WAR:
                if (elapsed >= gameRules.warWindow) {
                    breachCount++;
                    failGame("War failure: hostile " + f->callsign + " was not cleared or intercepted");
                }
                break;
            case PR_HIJACK:
                if (elapsed >= gameRules.hijackWindow) {
                    hijackCount++;
                    adjustCred(-gameRules.penFailHijack);
                    failGame("Hijack succeeded: " + f->callsign + " was not intercepted in time");
                }
                break;
            case PR_CYBER: {
                // stage 1 = a corridor goes down, stage 2 = the Control Tower is degraded
                int stage = f->cyberStage;
                if (elapsed >= gameRules.cyberCorridorTicks && stage < 1) {
                    stage = 1;
                    cout << "  CYBER: " << f->callsign << " attack not countered - corridor DISABLED.\n";
                }
                if (elapsed >= gameRules.cyberTowerTicks && f->cyberStage < 2 && stage < 2) {
                    stage = 2;
                    cout << "  CYBER: Control Tower DEGRADED - routing costs 2 actions, penalties +" << gameRules.penTowerExtra << ".\n";
                    if (!towerBreachCounted) {
                        towerBreachCounted = true;
                        breachCount++;
                        adjustCred(-gameRules.penFailCyber);
                    }
                    if (gameRules.cyberTowerFatal) failGame("Cyber breach: Control Tower taken down");
                }
                if (stage != f->cyberStage) { f->cyberStage = stage; recomputeCyberEffects(); }
                break;
            }
            case PR_FUEL:
                if (elapsed >= gameRules.fuelWindow) crashFlight(f, "low-fuel emergency not landed in time");
                break;
            case PR_MEDICAL:
                if (elapsed >= gameRules.medicalWindow) {
                    cout << "  PASSENGER CASUALTY aboard " << f->callsign << " (medical emergency ignored). Credibility -"
                         << gameRules.penMedical << "\n";
                    commandHistory->logCommand(currentTick, "CASUALTY", f->callsign, "medical window expired");
                    retireFlight(f);
                    adjustCred(-gameRules.penMedical);
                }
                break;
            case PR_WEATHER:
                if (elapsed >= gameRules.weatherWindow) crashFlight(f, "weather diversion not rerouted");
                break;
            case PR_MECHANICAL:
                if (elapsed >= gameRules.mechanicalWindow) crashFlight(f, "mechanical failure not landed in time");
                break;
            case PR_NORMAL:
                // a routine flight that waited too long runs low on fuel and becomes a fuel emergency
                if (f->status == FS_HOLDING && elapsed >= gameRules.normalWindow && f->airline != "NullAir") {
                    emergencyLanding->removeFlight(f);
                    f->priorityLevel = PR_FUEL;
                    f->emergencyStartTick = currentTick + 1;
                    dispatchInsert(f);
                    cout << "  " << f->callsign << " declares BINGO FUEL (routine arrival waited " << elapsed
                         << " ticks). Priority -> FUEL.\n";
                }
                break;
            default: break;
        }
    }
    delete[] flights;
}

// Step 4 of the tick: a missing flight nobody found drifts into the Restricted Zone
void GameEngine::checkMissingFlights() {
    for (MissingFlight* m = missingFlightHead; m != nullptr && !gameOver; m = m->next) {
        if (m->located) continue;
        int elapsed = currentTick - m->spawnTick + 1;
        if (elapsed >= m->tickWindow) {
            breachCount++;
            cout << "  HIJACK-STYLE ALARM: " << m->name << " drifted into the Restricted Zone!\n";
            failGame("Restricted Zone breach: missing flight " + m->name + " was not located in time");
        }
    }
}

// Rebuilds which corridors are shut and whether the tower is degraded, based on the
// cyber attacks that are still active. Also used when an undo brings an attack back.
void GameEngine::recomputeCyberEffects() {
    airspaceGraph->enableAllCorridors();
    towerDegraded = false;
    for (Flight* f = crewRegistration->head(); f != nullptr; f = f->next)
        if (f->priorityLevel == PR_CYBER && !f->resolved) {
            if (f->cyberStage >= 1 && f->corridorA >= 0) airspaceGraph->setCorridorEnabled(f->corridorA, f->corridorB, false);
            if (f->cyberStage >= 2) towerDegraded = true;
        }
}

// ---- what the player sees -----------------------------------------------------------

static void boxLine(const string& text) { cout << "| " << padRight(text, 56) << " |\n"; }

void GameEngine::displayState() const {
    int seconds = (currentTick - 1) * 30;
    string actions = to_string(gameRules.actionsPerTurn);
    cout << "\n+----------------------------------------------------------+\n";
    boxLine("TICK " + twoDigits(currentTick) + " / " + to_string(gameRules.maxTicks) + " | Time: " + twoDigits(seconds / 60) + ":" +
            twoDigits(seconds % 60) + " | Actions: " + actions + "/" + actions);
    boxLine("Credibility: " + to_string(credibilityScore) + " | Active Flights: " + to_string(crewRegistration->getFlightCount()) +
            " | Pending Emerg: " + to_string(emergencyLanding->emergencyCount()));
    if (towerDegraded) boxLine("!! TOWER DEGRADED: routing costs 2 actions, penalties +5 !!");
    cout << "+----------------------------------------------------------+\n";
    displayRadar();
}

void GameEngine::displayRadar() const {
    cout << "RADAR\n";
    if (crewRegistration->getFlightCount() == 0) cout << "  (sky is clear)\n";
    for (Flight* f = crewRegistration->head(); f != nullptr; f = f->next) {
        cout << "  [" << f->currentSector << "] " << f->callsign << " " << f->aircraftType << " -> "
             << (f->assignedRunway.empty() ? string("(no runway yet)") : f->assignedRunway)
             << " | fuel " << f->fuelRemaining << " | " << (f->status == FS_CLEARED ? "CLEARED" : "HOLDING");
        if (f->priorityLevel < PR_NORMAL) cout << " | " << priorityName(f->priorityLevel) << " T-" << ticksRemaining(f);
        if (f->fuelRemaining <= 3) cout << " | LOW FUEL!";
        cout << " | " << f->pilotName << "\n";
    }
    for (MissingFlight* m = missingFlightHead; m != nullptr; m = m->next)
        if (!m->located)
            cout << "  [LOST] " << m->name << " last seen " << m->lastKnownSector << " | window T-"
                 << (m->tickWindow - (currentTick - m->spawnTick)) << " | needs cred >= " << m->credThreshold << "\n";
}

void GameEngine::showGameMenu() const {
    cout << "\n------------------------- GAME MENU -------------------------\n";
    if (menuLineCount > 0) for (int i = 0; i < menuLineCount; i++) cout << menuTextLines[i] << "\n";
    else cout << "(gamemenu.txt not found)\n[01] Register Aircraft   [02] Register Crew   [03] Search Flight   [04] Add Normal\n"
                 "[05] Add Emergency   [06] Next Landing   [07] Clear   [08] Reroute   [09] Intercept   [10] Escalate\n"
                 "[11] Counter Cyber   [12] Undo   [13] Pending   [14] Crew   [15] Flights   [16] Airspace   [17] BFS\n"
                 "[18] DFS   [19] Missing Search   [20] Fastest Route   [21] MST   [22] BST vs AVL   [23] End Turn   [24] Exit\n";
    cout << "-------------------------------------------------------------\n";
}

// ---- the game loop: one pass = one turn = one tick ---------------------------------------

void GameEngine::playGame() {
    spawnScheduledEvents();                    // anything scheduled for tick 1
    while (!gameOver && !quitRequested) {
        displayState();
        showGameMenu();
        remainingActions = gameRules.actionsPerTurn;
        turnEndRequested = false;
        while (remainingActions > 0 && !turnEndRequested && !gameOver && !quitRequested) {
            cout << "Actions left: " << remainingActions << "/" << gameRules.actionsPerTurn << "  ('?' shows the menu, 23 ends the turn)\n";
            string line;
            if (!readInputLine("Choice: ", line)) { quitRequested = true; gameFailureCause = "Input stream closed"; break; }
            if (line.empty()) continue;
            if (line == "?") { showGameMenu(); continue; }
            int choice;
            if (!toInt(line, choice)) { wrongCommand("Invalid menu choice '" + line + "'"); continue; }
            handleChoice(choice);
        }
        if (gameOver || quitRequested) break;
        if (!turnEndRequested) cout << "\n[All actions used - the turn ends automatically]\n";
        advanceTick();
    }
}

// ===========================================================================
// MODULE 10 (Student 3) - Game Loop & UI : the 24 menu commands
//
// Every command checks its input and reports back with one of three results:
//   CMD_OK      it worked, so it uses up an action
//   CMD_WRONG   wrong command: -5 credibility, no action used up
//   CMD_NOCOST  nothing happened, no penalty
// Commands 07-11 are undoable, so they save a snapshot BEFORE changing the flight.
// ===========================================================================

void GameEngine::handleChoice(int choice) {
    if (choice < 1 || choice > 24) { wrongCommand("Invalid menu choice " + to_string(choice)); return; }

    bool isFree = (choice == 13 || choice == 14 || choice == 15 || choice == 16 || choice == 22 || choice == 23 || choice == 24);
    bool isRouting = (choice == 6 || choice == 7 || choice == 8 || choice == 20);
    int cost = isFree ? 0 : 1;
    if (isRouting && towerDegraded) cost = 2;      // a degraded tower makes routing cost 2 actions
    if (cost > remainingActions) {
        cout << "  Not enough actions: this command costs " << cost << " (tower degraded). Use [23] to end the turn.\n";
        return;
    }

    CmdResult result = CMD_OK;
    switch (choice) {
        case 1:  result = cmdRegisterAircraft(0); break;
        case 2:  result = cmdRegisterCrew(); break;
        case 3:  result = cmdSearchFlight(); break;
        case 4:  result = cmdRegisterAircraft(1); break;
        case 5:  result = cmdRegisterAircraft(2); break;
        case 6:  result = cmdProcessNext(); break;
        case 7:  result = cmdClearFlight(); break;
        case 8:  result = cmdReroute(); break;
        case 9:  result = cmdIntercept(); break;
        case 10: result = cmdEscalate(); break;
        case 11: result = cmdCounterCyber(); break;
        case 12: result = cmdUndo(); break;
        case 13: emergencyLanding->displayPending(); break;
        case 14: crewRegistration->displayAllCrew(); break;
        case 15:
            crewRegistration->displayAllFlights();
            cout << "Manifest (BST in-order, alphabetical):\n";
            flightBst->inorderTraversal();
            crewRegistration->displayHashStats();
            commandHistory->displayHistory(5);
            break;
        case 16: cmdDisplayAirspace(); break;
        case 17: result = cmdBfs(); break;
        case 18: result = cmdDfs(); break;
        case 19: result = cmdMissingSearch(); break;
        case 20: result = cmdFastestRoute(); break;
        case 21: result = cmdMst(); break;
        case 22: cmdCompareTrees(); break;
        case 23: turnEndRequested = true; cout << "  Ending turn...\n"; break;
        case 24: {
            string answer = ask("  Exiting counts as a LOSS with your current score. Confirm (y/n): ");
            if (equalsIgnoreCase(answer, "y")) { quitRequested = true; gameFailureCause = "Exited to main menu"; }
            break;
        }
    }
    if (result == CMD_OK) remainingActions -= cost;
    if (inputClosed()) { quitRequested = true; gameFailureCause = "Input stream closed"; }
}

// A war/hijack/cyber threat is solved: the flight goes back to normal flow and the player is rewarded
void GameEngine::settleThreat(Flight* f, int gain) {
    emergencyLanding->removeFlight(f);
    f->resolved = true;
    f->priorityLevel = PR_NORMAL;
    f->status = FS_HOLDING;
    f->routeLen = 0;
    f->routeIdx = 0;
    f->hopTicksLeft = 0;
    f->emergencyStartTick = currentTick;
    dispatchInsert(f);
    int before = credibilityScore;
    adjustCred(gain);
    resolvedEmergencyCount++;
    commandHistory->setTopDeltas(credibilityScore - before, 1);       // remembered so undo can take it back
    cout << "  Credibility +" << (credibilityScore - before) << " -> " << credibilityScore << "\n";
}

// Sends a flight to a runway (the route was already checked) and prints the radio chatter
void GameEngine::clearFlightCore(Flight* f, int runwayIdx, const char* snapshotAction) {
    if (snapshotAction) commandHistory->pushSnapshot(f, snapshotAction);   // save the "before" picture first
    emergencyLanding->removeFlight(f);                                      // cleared flights leave the waiting line
    string error;
    assignRoute(f, runwayIdx, error);
    if (snapshotAction) commandHistory->setTopDeltas(0, 0);
    string runway = airspaceGraph->getSectorName(runwayIdx);
    cout << "  CRO: \"" << f->callsign << ", vector " << airspaceGraph->getSectorName(f->route[1]) << ", cleared for landing " << runway << ".\"\n"
         << "  " << f->callsign << ": \"Wilco, cleared " << runway << ", " << f->callsign << ".\"  (Roger)\n";
}

// [01] full registration, [04] quick normal arrival, [05] quick emergency arrival
CmdResult GameEngine::cmdRegisterAircraft(int mode) {
    string airline = "BlackBox", origin = "Unknown", destination = "BitLand";
    int passengers = 100, fuel = 15, priority = PR_NORMAL;

    string callsign = toUpper(ask("Callsign: "));
    if (callsign.empty() || callsign.find(' ') != string::npos || callsign.find('|') != string::npos) {
        wrongCommand("callsign must be non-empty without spaces");
        return CMD_WRONG;
    }
    if (crewRegistration->findFlight(callsign) != nullptr) { wrongCommand("callsign " + callsign + " is already registered"); return CMD_WRONG; }

    string type = ask("Aircraft type: ");
    if (type.empty()) type = "Unknown";
    if (mode == 0) {                                // the full form asks for everything
        string text;
        text = ask("Airline: ");      if (!text.empty()) airline = text;
        text = ask("Origin: ");       if (!text.empty()) origin = text;
        text = ask("Destination: ");  if (!text.empty()) destination = text;
        if (readInputInt("Passenger count: ", passengers) != 1 || passengers < 0) { wrongCommand("invalid passenger count"); return CMD_WRONG; }
        if (readInputInt("Fuel remaining (ticks): ", fuel) != 1 || fuel < 1) { wrongCommand("invalid fuel value"); return CMD_WRONG; }
    }

    string sectorText = ask("Current sector (name or index): ");
    int sector = resolveSector(sectorText);
    if (sector < 0 || airspaceGraph->isRunway(sector)) { wrongCommand("sector '" + sectorText + "' does not exist or is a runway"); return CMD_WRONG; }
    string runwayText = ask("Runway (e.g. 17): ");
    int runway = resolveRunway(runwayText);
    if (runway < 0) { wrongCommand("runway '" + runwayText + "' does not exist"); return CMD_WRONG; }

    if (mode == 0 || mode == 2) {
        int highest = (mode == 2) ? 8 : 9;
        int status = readInputInt("Priority (1=War 2=Hijack 3=Cyber 4=Missing 5=Fuel 6=Medical 7=Weather 8=Mech 9=Normal): ", priority);
        if (status != 1 || priority < 1 || priority > highest || priority == PR_MISSING) { wrongCommand("invalid priority level"); return CMD_WRONG; }
    }

    Flight* f = new Flight();
    f->callsign = callsign;  f->aircraftType = type;  f->airline = airline;
    f->origin = origin;      f->destination = destination;
    f->passengerCount = passengers;  f->fuelRemaining = fuel;
    f->currentSector = airspaceGraph->getSectorName(sector);
    f->assignedRunway = airspaceGraph->getSectorName(runway);
    f->priorityLevel = priority;
    f->arrivalTick = currentTick;  f->emergencyStartTick = currentTick;
    assignPilot(f);
    if (!registerFlight(f)) { wrongCommand("registry is full"); return CMD_WRONG; }

    cout << "  Registered " << callsign << " (" << type << ") in " << airspaceGraph->getSectorName(sector) << ", priority " << priority
         << " " << priorityName(priority) << ". Added to the " << (priority == PR_NORMAL ? "normal queue" : "emergency heap")
         << ", hash table, BST and AVL.\n";
    commandHistory->logCommand(currentTick, "REGISTER", callsign, priorityName(priority));
    return CMD_OK;
}

// [02]
CmdResult GameEngine::cmdRegisterCrew() {
    string id = ask("Employee ID: ");
    if (id.empty() || id.find('|') != string::npos || crewRegistration->crewIdExists(id)) { wrongCommand("employee id empty or already used"); return CMD_WRONG; }
    string name = ask("Name: ");
    if (name.empty() || name.find('|') != string::npos) { wrongCommand("name cannot be empty"); return CMD_WRONG; }

    string role = ask("Role (Pilot / Co-Pilot / Cabin Crew): ");
    if (equalsIgnoreCase(role, "pilot")) role = "Pilot";
    else if (equalsIgnoreCase(role, "co-pilot")) role = "Co-Pilot";
    else if (equalsIgnoreCase(role, "cabin crew") || equalsIgnoreCase(role, "cabin_crew")) role = "Cabin Crew";
    else { wrongCommand("role must be Pilot, Co-Pilot or Cabin Crew"); return CMD_WRONG; }

    string callsign = toUpper(ask("Assigned callsign ('-' for none): "));
    if (callsign != "-" && crewRegistration->findFlight(callsign) == nullptr) { wrongCommand("callsign " + callsign + " is not an active flight"); return CMD_WRONG; }
    crewRegistration->addCrew(id, name, role, callsign);
    cout << "  Crew member " << name << " (" << role << ") registered.\n";
    commandHistory->logCommand(currentTick, "REGISTER_CREW", callsign, name);
    return CMD_OK;
}

// [03] look a flight up through the hash table
CmdResult GameEngine::cmdSearchFlight() {
    string callsign = toUpper(ask("Callsign to search: "));
    Flight* f = crewRegistration->findFlight(callsign);
    if (!f) { wrongCommand("flight " + callsign + " does not exist"); return CMD_WRONG; }
    cout << "  Found via hash table in " << crewRegistration->lookupProbes(callsign) << " probe(s) (AVL index agrees: "
         << (flightAvl->search(callsign) == f ? "yes" : "NO") << ").\n";
    printFlightHeader();
    printFlightLine(f);
    cout << "  Airline " << f->airline << " | " << f->origin << " -> " << f->destination << " | pax " << f->passengerCount
         << " | pilot " << f->pilotName << (f->threatName.empty() ? "" : " | threat ") << f->threatName << "\n";
    commandHistory->logCommand(currentTick, "SEARCH", callsign);
    return CMD_OK;
}

// [06] lands whoever is next in line (the normal queue first, then the emergency heap)
CmdResult GameEngine::cmdProcessNext() {
    Flight* f = emergencyLanding->peekNextLanding();
    if (!f) { cout << "  No pending arrivals.\n"; return CMD_NOCOST; }

    // some flights can't simply be landed: tell the player which command to use instead
    if (!f->resolved && f->priorityLevel <= PR_CYBER) {
        cout << "  Next in line is " << f->callsign << " (" << priorityName(f->priorityLevel)
             << ") - it cannot be landed yet: use [" << (f->priorityLevel == PR_CYBER ? "11] Counter Cyber" : "09] Intercept") << ".\n";
        return CMD_NOCOST;
    }
    if (!f->resolved && f->priorityLevel == PR_WEATHER) {
        cout << "  Next in line is " << f->callsign << " (WEATHER) - reroute it with [08].\n";
        return CMD_NOCOST;
    }

    int runway = airspaceGraph->findSector(f->assignedRunway);
    int source = airspaceGraph->findSector(f->currentSector);
    Route r = (runway >= 0) ? routeFinder->findFastestRoute(source, runway) : Route();
    if (!r.found) {                                 // planned runway missing or unreachable: use the nearest one
        bool emergency = f->priorityLevel >= PR_FUEL && f->priorityLevel <= PR_MECHANICAL;
        r = routeFinder->findNearestRunway(source, emergency);
        if (!r.found) r = routeFinder->findNearestRunway(source, false);
        if (!r.found) { cout << "  " << f->callsign << " has no reachable runway right now.\n"; return CMD_NOCOST; }
        runway = r.path[r.length - 1];
    }
    f = emergencyLanding->nextLanding();                   // now take it out of the line for real
    cout << "  Processing next landing: " << f->callsign << " (" << priorityName(f->priorityLevel) << ")\n";
    clearFlightCore(f, runway, nullptr);            // [06] is not undoable
    commandHistory->logCommand(currentTick, "PROCESS_NEXT", f->callsign, "to " + airspaceGraph->getSectorName(runway));
    return CMD_OK;
}

// [07] clear a flight for a runway (also ends a war threat)
CmdResult GameEngine::cmdClearFlight() {
    string callsign = toUpper(ask("Callsign: "));
    Flight* f = crewRegistration->findFlight(callsign);
    if (!f) { wrongCommand("flight " + callsign + " does not exist"); return CMD_WRONG; }
    string runwayText = ask("Runway: ");
    int runway = resolveRunway(runwayText);
    if (runway < 0) { wrongCommand("runway '" + runwayText + "' does not exist"); return CMD_WRONG; }

    if (f->priorityLevel == PR_WAR && !f->resolved) {       // clearing a war aircraft sends it out of our airspace
        commandHistory->pushSnapshot(f, "CLEAR(war)");
        cout << "  Tally! CRO: \"" << callsign << ", you are cleared out of BitLand airspace.\" Bandit neutralised.\n";
        settleThreat(f, gameRules.gainWar);
        commandHistory->logCommand(currentTick, "CLEAR", callsign, "war aircraft cleared");
        return CMD_OK;
    }
    if (f->priorityLevel == PR_HIJACK && !f->resolved) { wrongCommand("clearing a hijacked aircraft escalates the emergency - use [09] Intercept"); return CMD_WRONG; }
    if (f->priorityLevel == PR_CYBER && !f->resolved) { wrongCommand(callsign + " is under cyber attack - use [11] Counter Cyber first"); return CMD_WRONG; }
    if (f->priorityLevel == PR_WEATHER && !f->resolved) { wrongCommand("weather diversion needs [08] Reroute"); return CMD_WRONG; }
    if (f->status == FS_CLEARED) { wrongCommand(callsign + " is already cleared - use [08] Reroute to change runway"); return CMD_WRONG; }

    Route r = routeFinder->findFastestRoute(airspaceGraph->findSector(f->currentSector), runway);
    if (!r.found) { wrongCommand(callsign + " cannot reach " + airspaceGraph->getSectorName(runway) + " from " + f->currentSector); return CMD_WRONG; }
    bool emergency = f->priorityLevel >= PR_FUEL && f->priorityLevel <= PR_MECHANICAL;
    if (emergency && !airspaceGraph->isEmergencyRunway(runway))
        cout << "  Warning: " << airspaceGraph->getSectorName(runway) << " is not emergency-capable (landing there costs -" << gameRules.penWrongRunway << ").\n";
    clearFlightCore(f, runway, "CLEAR");
    routeFinder->printRoute(r);
    commandHistory->logCommand(currentTick, "CLEAR", callsign, "to " + airspaceGraph->getSectorName(runway));
    return CMD_OK;
}

// [08] send a flight to a different runway (this is how a weather diversion is solved)
CmdResult GameEngine::cmdReroute() {
    string callsign = toUpper(ask("Callsign: "));
    Flight* f = crewRegistration->findFlight(callsign);
    if (!f) { wrongCommand("flight " + callsign + " does not exist"); return CMD_WRONG; }
    string runwayText = ask("Alternate runway: ");
    int runway = resolveRunway(runwayText);
    if (runway < 0) { wrongCommand("runway '" + runwayText + "' does not exist"); return CMD_WRONG; }
    if (!f->resolved && f->priorityLevel <= PR_CYBER) {
        wrongCommand(callsign + " has an unresolved " + string(priorityName(f->priorityLevel)) + " event - handle it with [07]/[09]/[11]");
        return CMD_WRONG;
    }
    if (f->assignedRunway == airspaceGraph->getSectorName(runway)) { wrongCommand(callsign + " is already assigned to " + f->assignedRunway); return CMD_WRONG; }
    Route r = routeFinder->findFastestRoute(airspaceGraph->findSector(f->currentSector), runway);
    if (!r.found) { wrongCommand(callsign + " cannot reach " + airspaceGraph->getSectorName(runway)); return CMD_WRONG; }

    bool weatherDiversion = (f->priorityLevel == PR_WEATHER && !f->resolved);
    commandHistory->pushSnapshot(f, "REROUTE");
    clearFlightCore(f, runway, nullptr);            // the snapshot was already saved on the line above
    if (weatherDiversion) {
        f->resolved = true;
        f->priorityLevel = PR_NORMAL;
        f->emergencyStartTick = currentTick;
        resolvedEmergencyCount++;
        commandHistory->setTopDeltas(0, 1);
        cout << "  Weather diversion handled.\n";
    } else commandHistory->setTopDeltas(0, 0);
    routeFinder->printRoute(r);
    commandHistory->logCommand(currentTick, "REROUTE", callsign, "to " + airspaceGraph->getSectorName(runway));
    return CMD_OK;
}

// [09] intercept a war aircraft or a hijacked plane
CmdResult GameEngine::cmdIntercept() {
    string callsign = toUpper(ask("Callsign: "));
    Flight* f = crewRegistration->findFlight(callsign);
    if (!f) { wrongCommand("flight " + callsign + " does not exist"); return CMD_WRONG; }
    if (f->resolved || (f->priorityLevel != PR_WAR && f->priorityLevel != PR_HIJACK)) {
        wrongCommand(callsign + " is not an active war/hijack target");
        return CMD_WRONG;
    }
    bool isWar = (f->priorityLevel == PR_WAR);
    commandHistory->pushSnapshot(f, "INTERCEPT");
    if (isWar) cout << "  Bandit " << callsign << " intercepted. Fighters engaged - WAR threat countered.\n";
    else       cout << "  Intercept team dispatched. HIJACK countered on " << callsign << ".\n";
    settleThreat(f, isWar ? gameRules.gainWar : gameRules.gainHijack);
    commandHistory->logCommand(currentTick, "INTERCEPT", callsign, isWar ? "war" : "hijack");
    return CMD_OK;
}

// [10] a waiting routine flight declares low fuel so it jumps the queue (our own definition, see README)
CmdResult GameEngine::cmdEscalate() {
    string callsign = toUpper(ask("Callsign: "));
    Flight* f = crewRegistration->findFlight(callsign);
    if (!f) { wrongCommand("flight " + callsign + " does not exist"); return CMD_WRONG; }
    if (f->priorityLevel != PR_NORMAL || f->status != FS_HOLDING) { wrongCommand("only a waiting NORMAL arrival can be escalated"); return CMD_WRONG; }
    commandHistory->pushSnapshot(f, "ESCALATE");
    emergencyLanding->removeFlight(f);
    f->priorityLevel = PR_FUEL;
    f->emergencyStartTick = currentTick;
    dispatchInsert(f);
    commandHistory->setTopDeltas(0, 0);
    cout << "  " << callsign << " escalated to FUEL priority (window " << gameRules.fuelWindow << " ticks) and moved to the emergency heap.\n";
    commandHistory->logCommand(currentTick, "ESCALATE", callsign, "NORMAL -> FUEL");
    return CMD_OK;
}

// [11] stop a cyber attack
CmdResult GameEngine::cmdCounterCyber() {
    string callsign = toUpper(ask("Callsign under cyber attack: "));
    Flight* f = crewRegistration->findFlight(callsign);
    if (!f) { wrongCommand("flight " + callsign + " does not exist"); return CMD_WRONG; }
    if (f->priorityLevel != PR_CYBER || f->resolved) { wrongCommand(callsign + " is not under an active cyber attack"); return CMD_WRONG; }
    commandHistory->pushSnapshot(f, "COUNTER_CYBER");
    cout << "  Cyber team engaged. Attack by " << f->threatName << " COUNTERED.\n";
    settleThreat(f, gameRules.gainCyber);
    recomputeCyberEffects();                        // corridors and tower come back
    commandHistory->logCommand(currentTick, "COUNTER_CYBER", callsign, "network restored");
    return CMD_OK;
}

// [12] take back the last command from 07-11
CmdResult GameEngine::cmdUndo() {
    Snapshot top;
    if (!commandHistory->peekSnapshot(top)) { wrongCommand("nothing to undo"); return CMD_WRONG; }
    Flight* f = crewRegistration->findFlight(top.callsign);
    if (f) emergencyLanding->removeFlight(f);              // take it out of the queue/heap before its priority changes back
    Snapshot restored;
    if (!commandHistory->undo(*crewRegistration, restored)) {
        cout << "  " << top.callsign << " is no longer active - the " << top.actionName << " snapshot was discarded.\n";
        commandHistory->logCommand(currentTick, "UNDO", top.callsign, "flight gone");
        return CMD_OK;
    }
    f = crewRegistration->findFlight(restored.callsign);
    dispatchInsert(f);                              // it is waiting again, so it goes back in the line
    adjustCred(-restored.credDelta);
    resolvedEmergencyCount -= restored.resolvedDelta;
    if (resolvedEmergencyCount < 0) resolvedEmergencyCount = 0;
    recomputeCyberEffects();
    cout << "  UNDO: " << restored.actionName << " on " << restored.callsign << " reverted.\n";
    commandHistory->logCommand(currentTick, "UNDO", restored.callsign, "reverted " + restored.actionName);
    return CMD_OK;
}

// [16]
void GameEngine::cmdDisplayAirspace() const {
    airspaceGraph->displayAdjacencyList();
    airspaceGraph->displayAdjacencyMatrix();
    cout << "Network rule check (manual section 4.3.1):\n";
    airspaceGraph->validateNetwork(true);
}

// [17]
CmdResult GameEngine::cmdBfs() {
    string text = ask("Source sector (blank = Control Tower): ");
    int source = text.empty() ? airspaceGraph->findSector("Control Tower") : resolveSector(text);
    if (source < 0) { wrongCommand("sector '" + text + "' does not exist"); return CMD_WRONG; }
    cout << "  BFS radar sweep from " << airspaceGraph->getSectorName(source) << ":\n";
    radarSweep->bfsFrom(source, true);
    cout << "  Sectors within 2 hops of the Control Tower:\n";
    if (radarSweep->sectorsWithinHops(airspaceGraph->findSector("Control Tower"), 2, true) == 0) cout << "    (none)\n";
    commandHistory->logCommand(currentTick, "BFS", "", airspaceGraph->getSectorName(source));
    return CMD_OK;
}

// [18]
CmdResult GameEngine::cmdDfs() {
    string text = ask("Source sector (blank = Alpha Tree): ");
    int source = text.empty() ? airspaceGraph->findSector("Alpha Tree") : resolveSector(text);
    if (source < 0) { wrongCommand("sector '" + text + "' does not exist"); return CMD_WRONG; }
    cout << "  DFS sector traversal from " << airspaceGraph->getSectorName(source) << ":\n";
    radarSweep->dfsFrom(source);
    int alpha = airspaceGraph->findSector("Alpha Tree"), runway17 = airspaceGraph->findSector("Runway 17");
    int zone = airspaceGraph->findSector("Restricted Zone");
    if (alpha >= 0 && runway17 >= 0)
        cout << "  Runway 17 reachable from Alpha Tree: " << (radarSweep->isReachableDFS(alpha, runway17) ? "YES" : "NO") << "\n";
    for (MissingFlight* m = missingFlightHead; m != nullptr; m = m->next)
        if (!m->located && zone >= 0)
            cout << "  Path " << m->name << " (" << m->lastKnownSector << ") -> Restricted Zone: "
                 << (radarSweep->isReachableDFS(airspaceGraph->findSector(m->lastKnownSector), zone) ? "YES" : "NO") << "\n";
    commandHistory->logCommand(currentTick, "DFS", "", airspaceGraph->getSectorName(source));
    return CMD_OK;
}

// [19] search for a missing flight (needs enough credibility, see Table 6)
CmdResult GameEngine::cmdMissingSearch() {
    string name = ask("Missing flight name: ");
    MissingFlight* m = findMissing(name);
    if (!m || m->located) { wrongCommand("no unresolved missing flight called '" + name + "'"); return CMD_WRONG; }
    if (credibilityScore < m->credThreshold) {
        wrongCommand("credibility " + to_string(credibilityScore) + " is below the " + to_string(m->credThreshold) +
                     " required to search for " + m->name);
        return CMD_WRONG;
    }
    int sector = airspaceGraph->findSector(m->lastKnownSector);
    cout << "  BFS search from Control Tower to " << m->lastKnownSector << ":\n";
    if (!radarSweep->searchMissingFlight(sector)) {
        cout << "  " << m->name << " NOT located (no open corridor path). Restore the network and try again before the window closes.\n";
        commandHistory->logCommand(currentTick, "SEARCH_MISSING", m->name, "failed");
        return CMD_OK;
    }
    m->located = true;
    int before = credibilityScore;
    adjustCred(gameRules.gainMissing);
    resolvedEmergencyCount++;
    cout << "  " << m->name << " LOCATED in " << m->lastKnownSector << ". Credibility +" << (credibilityScore - before)
         << " -> " << credibilityScore << "\n";
    commandHistory->logCommand(currentTick, "SEARCH_MISSING", m->name, "located");

    // found inside the Restricted Zone: that sets off a hijack-style alarm, so a hijack flight appears
    if (airspaceGraph->getSectorKind(sector) == SK_RESTRICTED && crewRegistration->findFlight(toUpper(m->name)) == nullptr) {
        cout << "  *** HIJACK-STYLE ALARM *** " << m->name << " is inside the Restricted Zone! Intercept with [09] within "
             << gameRules.hijackWindow << " ticks.\n";
        Flight* f = new Flight();
        f->callsign = toUpper(m->name);
        f->aircraftType = "Unknown";
        f->airline = "Unknown";
        f->origin = "Unknown";
        f->destination = "Unknown";
        f->fuelRemaining = 20;
        f->currentSector = m->lastKnownSector;
        f->priorityLevel = PR_HIJACK;
        f->arrivalTick = currentTick;
        f->emergencyStartTick = currentTick;
        f->threatName = "Unknown (hijack-style alarm)";
        Route nearest = routeFinder->findNearestRunway(sector, true);
        if (nearest.found) f->assignedRunway = airspaceGraph->getSectorName(nearest.path[nearest.length - 1]);
        assignPilot(f);
        registerFlight(f);
    }
    return CMD_OK;
}

// [20] fastest route (Dijkstra) from a sector or a flight to a runway
CmdResult GameEngine::cmdFastestRoute() {
    string text = ask("Source sector or callsign: ");
    Flight* f = crewRegistration->findFlight(toUpper(text));
    int source = f ? airspaceGraph->findSector(f->currentSector) : resolveSector(text);
    if (source < 0) { wrongCommand("'" + text + "' is neither a sector nor an active callsign"); return CMD_WRONG; }

    string runwayText = ask("Destination runway (blank = nearest emergency runway): ");
    Route r;
    if (runwayText.empty()) r = routeFinder->findNearestRunway(source, true);
    else {
        int runway = resolveRunway(runwayText);
        if (runway < 0) { wrongCommand("runway '" + runwayText + "' does not exist"); return CMD_WRONG; }
        r = routeFinder->findFastestRoute(source, runway);
    }
    cout << "  Fastest route from " << airspaceGraph->getSectorName(source) << ":\n";
    routeFinder->printRoute(r);
    routeFinder->printDijkstraTable(source);
    commandHistory->logCommand(currentTick, "DIJKSTRA", f ? f->callsign : string(""), airspaceGraph->getSectorName(source));
    return CMD_OK;
}

// [21] minimum radar coverage (Kruskal)
CmdResult GameEngine::cmdMst() {
    bool connected = radarMst->computeMST();
    cout << "  Minimum radar coverage (Kruskal):\n";
    radarMst->displayMST();
    if (connected) {
        cout << "  Minimality check:\n";
        radarMst->verifyConnectivity();
    }
    commandHistory->logCommand(currentTick, "MST", "", "cost " + to_string(radarMst->getTotalCost()));
    return CMD_OK;
}

// [22]
void GameEngine::cmdCompareTrees() const {
    cout << "Live indexes: " << flightBst->size() << " flights | BST height " << flightBst->height()
         << " | AVL height " << flightAvl->height() << "\n";
    flightAvl->displayRotationStats();
    cout << "\nDemo with 15 alphabetical callsigns:\n";
    runHeightComparisonDemo(pathFor("avl_demo.txt"));
}

// ===========================================================================
// MODULE 11 (Student 3) - File Persistence (LeaderBoard)
// Bad lines in the input files are skipped with a warning instead of crashing the game.
// ===========================================================================

static void warnLine(const string& file, int lineNo, const char* why) {
    cout << "  [warning] " << file << " line " << lineNo << " skipped: " << why << "\n";
}

// Counts the lines that hold data (not empty, not a '#' comment) - used to size the arrays
int LeaderBoard::countDataLines(const string& filename) {
    ifstream in(filename.c_str());
    if (!in.good()) return -1;
    int count = 0;
    string line;
    while (readLine(in, line)) {
        line = trim(line);
        if (!line.empty() && line[0] != '#') count++;
    }
    return count;
}

// ---- flights.txt ---------------------------------------------------------------
int LeaderBoard::loadFlights(const string& filename, Flight**& outFlights) {
    outFlights = nullptr;
    int capacity = countDataLines(filename);
    if (capacity < 0) { cout << "  [warning] cannot open " << filename << " - starting with no initial flights.\n"; return -1; }
    outFlights = new Flight*[capacity > 0 ? capacity : 1];
    ifstream in(filename.c_str());
    string line, f[11];
    int count = 0, lineNo = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        if (splitLine(line, '|', f, 11) != 11) { warnLine(filename, lineNo, "expected 11 fields"); continue; }
        int pax, fuel, priority, arrival;
        if (!toInt(f[5], pax) || !toInt(f[6], fuel) || !toInt(f[9], priority) || !toInt(f[10], arrival) ||
            pax < 0 || fuel < 1 || priority < 1 || priority > 9 || arrival < 0) { warnLine(filename, lineNo, "bad number"); continue; }
        if (f[0].empty()) { warnLine(filename, lineNo, "empty callsign"); continue; }
        Flight* fl = new Flight();
        fl->callsign = toUpper(f[0]);  fl->aircraftType = f[1];  fl->airline = f[2];
        fl->origin = f[3];  fl->destination = f[4];  fl->passengerCount = pax;  fl->fuelRemaining = fuel;
        fl->currentSector = f[7];  fl->assignedRunway = f[8];  fl->priorityLevel = priority;  fl->arrivalTick = arrival;
        outFlights[count++] = fl;
    }
    return count;
}

// ---- crew.txt ------------------------------------------------------------------
int LeaderBoard::loadCrew(const string& filename, Registration& reg) {
    ifstream in(filename.c_str());
    if (!in.good()) { cout << "  [warning] cannot open " << filename << " - no crew loaded.\n"; return -1; }
    string line, f[4];
    int count = 0, lineNo = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        if (splitLine(line, '|', f, 4) != 4 || f[0].empty() || f[1].empty()) { warnLine(filename, lineNo, "expected 4 fields"); continue; }
        if (reg.crewIdExists(f[0])) { warnLine(filename, lineNo, "duplicate employee id"); continue; }
        reg.addCrew(f[0], f[1], f[2], f[3]);
        count++;
    }
    return count;
}

// ---- airspace.txt --------------------------------------------------------------
bool LeaderBoard::loadAirspace(const string& filename, SpaceGraph& graph) {
    ifstream in(filename.c_str());
    if (!in.good()) { cout << "  [warning] cannot open " << filename << ".\n"; return false; }
    string line, f[4];
    int lineNo = 0, vertices = 0, edges = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        int parts = splitLine(line, '|', f, 4);
        if (f[0] == "V" && parts >= 3) {                    // V|name|kind
            int kind = -1;
            if (f[2] == "SECTOR") kind = SK_SECTOR;
            else if (f[2] == "RUNWAY") kind = SK_RUNWAY;
            else if (f[2] == "EMERGENCY_RUNWAY") kind = SK_EMERGENCY_RUNWAY;
            else if (f[2] == "RESTRICTED") kind = SK_RESTRICTED;
            if (kind == -1 || graph.addSector(f[1], kind) == -1) { warnLine(filename, lineNo, "bad vertex"); continue; }
            vertices++;
        } else if (f[0] == "E" && parts == 4) {             // E|from|to|ticks
            int weight;
            if (!toInt(f[3], weight) || weight <= 0 || !graph.addCorridor(f[1], f[2], weight)) { warnLine(filename, lineNo, "bad corridor"); continue; }
            edges++;
        } else warnLine(filename, lineNo, "unknown record");
    }
    return vertices > 0 && edges > 0;
}

// ---- scenario.txt --------------------------------------------------------------
int LeaderBoard::loadScenario(const string& filename, ScenarioEvent*& outEvents) {
    outEvents = nullptr;
    int capacity = countDataLines(filename);
    if (capacity < 0) { cout << "  [warning] cannot open " << filename << " - no scheduled events.\n"; return -1; }
    outEvents = new ScenarioEvent[capacity > 0 ? capacity : 1];
    ifstream in(filename.c_str());
    string line, f[11];
    int count = 0, lineNo = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        int parts = splitLine(line, '|', f, 11);
        ScenarioEvent& e = outEvents[count];
        if (f[0] == "E" && parts == 11) {                   // a normal event or emergency
            int tick, pax, fuel;
            if (!toInt(f[1], tick) || !toInt(f[6], pax) || !toInt(f[7], fuel) || tick < 1 || fuel < 1) { warnLine(filename, lineNo, "bad number"); continue; }
            e.tick = tick;  e.type = toUpper(f[2]);  e.callsign = toUpper(f[3]);  e.aircraftType = f[4];  e.airline = f[5];
            e.passengers = pax;  e.fuel = fuel;  e.sector = f[8];  e.runway = f[9];  e.threat = f[10];
            bool knownType = e.type == "NORMAL" || e.type == "FUEL" || e.type == "MEDICAL" || e.type == "WEATHER" ||
                             e.type == "MECHANICAL" || e.type == "HIJACK" || e.type == "CYBER" || e.type == "WAR";
            if (!knownType) { warnLine(filename, lineNo, "unknown event type"); continue; }
            count++;
        } else if (f[0] == "M" && parts == 6) {             // a missing flight
            int tick, window, threshold;
            if (!toInt(f[1], tick) || !toInt(f[4], window) || !toInt(f[5], threshold) || tick < 1 || window < 1) { warnLine(filename, lineNo, "bad number"); continue; }
            e.tick = tick;  e.type = "MISSING";  e.callsign = toUpper(f[2]);  e.sector = f[3];
            e.fuel = window;  e.passengers = threshold;     // MISSING reuses these two fields
            count++;
        } else warnLine(filename, lineNo, "unknown record");
    }
    return count;
}

// ---- rules.txt -----------------------------------------------------------------

// Sets one rule if the name is known and the value is in a sensible range
static bool applyRule(Rules& r, const string& key, int value) {
    struct Item { const char* name; int* target; int low; int high; };
    Item items[] = {
        {"MAX_TICKS", &r.maxTicks, 1, 500},            {"START_CRED", &r.startCred, 1, 200},
        {"MAX_CRED", &r.maxCred, 1, 1000},             {"ACTIONS_PER_TURN", &r.actionsPerTurn, 1, 5},
        {"WAR_WINDOW", &r.warWindow, 1, 30},           {"HIJACK_WINDOW", &r.hijackWindow, 1, 30},
        {"CYBER_CORRIDOR_TICKS", &r.cyberCorridorTicks, 1, 30}, {"CYBER_TOWER_TICKS", &r.cyberTowerTicks, 1, 30},
        {"FUEL_WINDOW", &r.fuelWindow, 1, 30},         {"MEDICAL_WINDOW", &r.medicalWindow, 1, 30},
        {"WEATHER_WINDOW", &r.weatherWindow, 1, 30},   {"MECHANICAL_WINDOW", &r.mechanicalWindow, 1, 30},
        {"NORMAL_WINDOW", &r.normalWindow, 1, 60},
        {"GAIN_LANDING", &r.gainLanding, 0, 100},      {"GAIN_HIJACK", &r.gainHijack, 0, 100},
        {"GAIN_CYBER", &r.gainCyber, 0, 100},          {"GAIN_WAR", &r.gainWar, 0, 100},
        {"GAIN_MISSING", &r.gainMissing, 0, 100},      {"PEN_WRONG", &r.penWrong, 0, 100},
        {"PEN_FAIL_HIJACK", &r.penFailHijack, 0, 200}, {"PEN_FAIL_CYBER", &r.penFailCyber, 0, 200},
        {"PEN_CRASH", &r.penCrash, 0, 200},            {"PEN_WRONG_RUNWAY", &r.penWrongRunway, 0, 100},
        {"PEN_MEDICAL", &r.penMedical, 0, 200},        {"PEN_TOWER_EXTRA", &r.penTowerExtra, 0, 100},
        {"CYBER_TOWER_FATAL", &r.cyberTowerFatal, 0, 1}
    };
    for (unsigned i = 0; i < sizeof(items) / sizeof(items[0]); i++)
        if (key == items[i].name) {
            if (value < items[i].low || value > items[i].high) return false;
            *items[i].target = value;
            return true;
        }
    return false;
}

bool LeaderBoard::loadRules(const string& filename, Rules& rules) {
    ifstream in(filename.c_str());
    if (!in.good()) { cout << "  [warning] cannot open " << filename << " - using default rules.\n"; return false; }
    Rules fresh;                                   // start from the defaults and overwrite what the file says
    fresh.winCount = 0;
    fresh.loseCount = 0;
    string line;
    int lineNo = 0, goodLines = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        size_t equals = line.find('=');
        if (equals == string::npos || equals == 0) { warnLine(filename, lineNo, "expected KEY=VALUE"); continue; }
        string key = toUpper(trim(line.substr(0, equals)));
        string value = trim(line.substr(equals + 1));
        if (key == "WIN")  { if (fresh.winCount < 4)  { fresh.winText[fresh.winCount++] = value;   goodLines++; } continue; }
        if (key == "LOSE") { if (fresh.loseCount < 8) { fresh.loseText[fresh.loseCount++] = value; goodLines++; } continue; }
        int number;
        if (!toInt(value, number) || !applyRule(fresh, key, number)) { warnLine(filename, lineNo, "unknown key or invalid value"); continue; }
        goodLines++;
    }
    if (goodLines == 0) { cout << "  [warning] " << filename << " is empty/corrupt - using default rules.\n"; return false; }

    Rules defaults;                                // if the file had no WIN/LOSE text, keep the default text
    if (fresh.winCount == 0) {
        fresh.winCount = defaults.winCount;
        for (int i = 0; i < defaults.winCount; i++) fresh.winText[i] = defaults.winText[i];
    }
    if (fresh.loseCount == 0) {
        fresh.loseCount = defaults.loseCount;
        for (int i = 0; i < defaults.loseCount; i++) fresh.loseText[i] = defaults.loseText[i];
    }
    if (fresh.startCred > fresh.maxCred) fresh.startCred = fresh.maxCred;
    rules = fresh;
    return true;
}

// about.txt and gamemenu.txt are shown exactly as written
int LeaderBoard::loadTextLines(const string& filename, string*& lines) {
    lines = nullptr;
    ifstream in(filename.c_str());
    if (!in.good()) return -1;
    int count = 0;
    string line;
    while (readLine(in, line)) count++;
    lines = new string[count > 0 ? count : 1];
    ifstream again(filename.c_str());
    int i = 0;
    while (i < count && readLine(again, line)) lines[i++] = line;
    return count;
}

// ---- leaderboard.txt -----------------------------------------------------------

// Reads every valid line of the leaderboard (bad lines are ignored)
int LeaderBoard::loadEntries(LeaderEntry*& out) const {
    out = nullptr;
    ifstream in(leaderboardFilePath.c_str());
    if (!in.good()) return 0;                      // no file yet = first game ever
    int capacity = 0;
    string line;
    while (readLine(in, line)) capacity++;
    if (capacity == 0) return 0;
    out = new LeaderEntry[capacity];
    ifstream again(leaderboardFilePath.c_str());
    string f[9];
    int count = 0;
    while (readLine(again, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        if (splitLine(line, '|', f, 9) != 9) continue;
        LeaderEntry e;
        if (!toInt(f[0], e.seq) || !toInt(f[3], e.cred) || !toInt(f[4], e.ticks) || !toInt(f[5], e.crashes) ||
            !toInt(f[6], e.hijacks) || !toInt(f[7], e.breaches)) continue;
        if (f[2] != "WIN" && f[2] != "LOSE") continue;
        e.cro = f[1];
        e.result = f[2];
        e.date = f[8];
        out[count++] = e;
    }
    return count;
}

// The ranking rule: WIN beats LOSE, then higher credibility, then more ticks, then the newer date
bool LeaderBoard::ranksBefore(const LeaderEntry& a, const LeaderEntry& b) {
    bool aWon = (a.result == "WIN"), bWon = (b.result == "WIN");
    if (aWon != bWon) return aWon;
    if (a.cred != b.cred) return a.cred > b.cred;
    if (a.ticks != b.ticks) return a.ticks > b.ticks;
    if (a.date != b.date) return a.date > b.date;
    return a.seq > b.seq;
}

// Adds one line at the END of the file, so earlier 
//results are never overwritten
bool LeaderBoard::saveResult(const string& commander, const string& result, int credibility,
                             int ticks, int crashes, int hijacks, int breaches) {
    LeaderEntry* old = nullptr;
    int number = loadEntries(old) + 1;             // this game's number
    delete[] old;
    ofstream out(leaderboardFilePath.c_str(), ios::app);
    if (!out.good()) { cout << "  [warning] cannot write " << leaderboardFilePath << ".\n"; return false; }
    out << number << "|" << commander << "|" << result << "|" << credibility << "|" << ticks << "|"
        << crashes << "|" << hijacks << "|" << breaches << "|" << currentDateTime() << "\n";
    return true;
}
// main leaderboard display class 
void LeaderBoard::displayLeaderboard() const {
    LeaderEntry* entries = nullptr;
    int n = loadEntries(entries);
    cout << "============================ LEADERBOARD ============================\n";
    if (n == 0) { cout << "  No games recorded yet. Play a game first!\n"; delete[] entries; return; }

    for (int i = 1; i < n; i++) {                  // insertion sort using the ranking rule
        LeaderEntry current = entries[i];
        int j = i - 1;
        while (j >= 0 && ranksBefore(current, entries[j])) { entries[j + 1] = entries[j]; j--; }
        entries[j + 1] = current;
    }
    cout << padRight("Rank", 6) << padRight("CRO", 18) << padRight("Result", 7) << padRight("Cred", 6) << padRight("Ticks", 6)
         << padRight("Crash", 6) << padRight("Hijack", 7) << padRight("Breach", 7) << "Date\n";
    for (int i = 0; i < n; i++)
        cout << padRight(to_string(i + 1), 6) << padRight(entries[i].cro, 18) << padRight(entries[i].result, 7)
             << padRight(to_string(entries[i].cred), 6) << padRight(to_string(entries[i].ticks), 6)
             << padRight(to_string(entries[i].crashes), 6) << padRight(to_string(entries[i].hijacks), 7)
             << padRight(to_string(entries[i].breaches), 7) << entries[i].date << "\n";
    delete[] entries;
}
