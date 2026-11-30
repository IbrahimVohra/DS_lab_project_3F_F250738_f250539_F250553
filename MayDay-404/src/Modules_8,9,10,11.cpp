#include "Student3.h"

// Module 8 - Fastest Intercept Route (Dijkstra)

// Min-heap for Dijkstra

PathHeap::PathHeap(int capacity) {
    capacity_ = (capacity < 4) ? 4 : capacity;
    data_ = new Entry[capacity_];
}

void PathHeap::siftUp(int i) {
    while (i > 0) {
        int parent = (i - 1) / 2;
        if (data_[i].dist >= data_[parent].dist)
            break;
        Entry temp = data_[i];
        data_[i] = data_[parent];
        data_[parent] = temp;
        i = parent;
    }
}

void PathHeap::siftDown(int i) {
    while (true) {
        int left = 2 * i + 1, right = 2 * i + 2, smallest = i;
        if (left < count_ && data_[left].dist < data_[smallest].dist)
            smallest = left;
        if (right < count_ && data_[right].dist < data_[smallest].dist)
            smallest = right;
        if (smallest == i)
            break;
        Entry temp = data_[i];
        data_[i] = data_[smallest];
        data_[smallest] = temp;
        i = smallest;
    }
}

void PathHeap::push(int vertex, int dist) {
    if (count_ == capacity_) { // Grow the heap when full.
        Entry* bigger = new Entry[capacity_ * 2];
        for (int i = 0; i < count_; i++)
            bigger[i] = data_[i];
        delete[] data_;
        data_ = bigger;
        capacity_ *= 2;
    }
    data_[count_].vertex = vertex;
    data_[count_].dist = dist;
    siftUp(count_);
    count_++;
}

bool PathHeap::pop(int& vertex, int& dist) {
    if (count_ == 0)
        return false;
    vertex = data_[0].vertex;
    dist = data_[0].dist;
    count_--;
    if (count_ > 0) {
        data_[0] = data_[count_];
        siftDown(0);
    }
    return true;
}

// Route finder

void RouteFinder::runDijkstra(int source, int* dist, int* parent) const {
    int n = graph_.getSectorCount();
    bool done[MAX_SECTORS];
    for (int i = 0; i < n; i++) {
        dist[i] = INF;
        parent[i] = -1;
        done[i] = false;
    }
    if (source < 0 || source >= n)
        return;

    PathHeap heap(n * n + 4); // A sector may appear in the heap more than once.
    dist[source] = 0;
    heap.push(source, 0);

    int u, d;
    while (heap.pop(u, d)) {
        if (done[u])
            continue;
        done[u] = true;
        if (graph_.isRunway(u) && u != source)
            continue; // Runways are destinations, not intermediate sectors.
        for (const AdjNode* e = graph_.neighbors(u); e != nullptr; e = e->next) {
            int v = e->to;
            int w = graph_.getWeight(u, v);
            if (w <= 0 || done[v])
                continue;
            if (dist[u] + w < dist[v]) {
                dist[v] = dist[u] + w;
                parent[v] = u;
                heap.push(v, dist[v]);
            }
        }
    }
}

// Trace the parents and reverse the path.
Route RouteFinder::buildRoute(int source, int target, const int* dist, const int* parent) const {
    Route r;
    if (target < 0 || target >= graph_.getSectorCount() || dist[target] >= INF)
        return r;
    int backwards[MAX_ROUTE_LEN], length = 0;
    for (int v = target; v != -1 && length < MAX_ROUTE_LEN; v = parent[v])
        backwards[length++] = v;
    if (backwards[length - 1] != source)
        return r;
    for (int i = 0; i < length; i++)
        r.path[i] = backwards[length - 1 - i];
    r.length = length;
    r.totalCost = dist[target];
    r.found = true;
    return r;
}

Route RouteFinder::findFastestRoute(int source, int destinationRunway) const {
    int n = graph_.getSectorCount();
    if (source < 0 || source >= n || destinationRunway < 0 || destinationRunway >= n)
        return Route();
    int dist[MAX_SECTORS], parent[MAX_SECTORS];
    runDijkstra(source, dist, parent);
    return buildRoute(source, destinationRunway, dist, parent);
}

Route RouteFinder::findFastestRoute(const string& sourceName, const string& runwayName) const {
    return findFastestRoute(graph_.findSector(sourceName), graph_.findSector(runwayName));
}

Route RouteFinder::findNearestRunway(int source, bool emergencyOnly) const {
    int n = graph_.getSectorCount();
    if (source < 0 || source >= n)
        return Route();
    int dist[MAX_SECTORS], parent[MAX_SECTORS];
    runDijkstra(source, dist, parent);
    int best = -1;
    for (int v = 0; v < n; v++) {
        bool candidate = emergencyOnly ? graph_.isEmergencyRunway(v) : graph_.isRunway(v);
        if (candidate && dist[v] < INF && (best == -1 || dist[v] < dist[best]))
            best = v;
    }
    return (best == -1) ? Route() : buildRoute(source, best, dist, parent);
}

void RouteFinder::printRoute(const Route& r) const {
    if (!r.found) {
        cout << "  No route available (destination unreachable).\n";
        return;
    }
    cout << "  Route: ";
    for (int i = 0; i < r.length; i++)
        cout << graph_.getSectorName(r.path[i]) << (i + 1 < r.length ? " -> " : "");
    cout << "\n  Total travel time: " << r.totalCost << " tick(s) = " << r.totalCost * 30 << " simulated seconds\n";
}

void RouteFinder::printDijkstraTable(int source) const {
    int n = graph_.getSectorCount();
    if (source < 0 || source >= n)
        return;
    int dist[MAX_SECTORS], parent[MAX_SECTORS];
    runDijkstra(source, dist, parent);
    cout << "  Dijkstra table from " << graph_.getSectorName(source) << ":\n    " << padRight("VERTEX", 24)
         << padRight("DIST", 8) << "PARENT\n";
    for (int v = 0; v < n; v++)
        cout << "    " << padRight(graph_.getSectorName(v), 24)
             << padRight(dist[v] >= INF ? "INF" : to_string(dist[v]), 8)
             << (parent[v] == -1 ? string("-") : graph_.getSectorName(parent[v])) << "\n";
}

// Module 9 - Minimum Radar Coverage (Kruskal)

UnionFind::UnionFind(int n) : parent_(new int[n]), rank_(new int[n]), sets_(n) {
    for (int i = 0; i < n; i++) {
        parent_[i] = i;
        rank_[i] = 0;
    }
}

int UnionFind::find(int x) {
    if (parent_[x] != x)
        parent_[x] = find(parent_[x]); // Path compression.
    return parent_[x];
}

bool UnionFind::unite(int a, int b) {
    int rootA = find(a), rootB = find(b);
    if (rootA == rootB)
        return false; // Same group means adding this edge would create a cycle.
    if (rank_[rootA] < rank_[rootB]) {
        int t = rootA;
        rootA = rootB;
        rootB = t;
    }
    parent_[rootB] = rootA;
    if (rank_[rootA] == rank_[rootB])
        rank_[rootA]++;
    sets_--;
    return true;
}

// Merge sort by edge weight.
void RadarMST::mergeSort(MSTEdge* arr, MSTEdge* temp, int low, int high) {
    if (high - low < 1)
        return;
    int middle = (low + high) / 2;
    mergeSort(arr, temp, low, middle);
    mergeSort(arr, temp, middle + 1, high);
    int i = low, j = middle + 1, k = low;
    while (i <= middle && j <= high)
        temp[k++] = (arr[j].w < arr[i].w) ? arr[j++] : arr[i++];
    while (i <= middle)
        temp[k++] = arr[i++];
    while (j <= high)
        temp[k++] = arr[j++];
    for (k = low; k <= high; k++)
        arr[k] = temp[k];
}

bool RadarMST::computeMST() {
    int n = graph_.getSectorCount();
    delete[] mstEdges_;
    mstEdges_ = nullptr;
    mstCount_ = 0;
    totalCost_ = 0;
    computed_ = true;
    if (n == 0) {
        components_ = 0;
        return false;
    }

    // Collect each open corridor once.
    MSTEdge* all = new MSTEdge[n * n];
    int edgeCount = 0;
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) {
            int w = graph_.getWeight(i, j);
            if (w > 0) {
                all[edgeCount].a = i;
                all[edgeCount].b = j;
                all[edgeCount].w = w;
                edgeCount++;
            }
        }

    // Sort by weight.
    MSTEdge* temp = new MSTEdge[edgeCount > 0 ? edgeCount : 1];
    mergeSort(all, temp, 0, edgeCount - 1);

    // Skip edges that would create a cycle.
    UnionFind groups(n);
    mstEdges_ = new MSTEdge[n];
    for (int e = 0; e < edgeCount; e++)
        if (groups.unite(all[e].a, all[e].b)) {
            mstEdges_[mstCount_++] = all[e];
            totalCost_ += all[e].w;
        }
    components_ = groups.setCount();
    delete[] all;
    delete[] temp;
    return components_ == 1;
}

void RadarMST::displayMST() const {
    if (!computed_) {
        cout << "  MST has not been computed yet.\n";
        return;
    }
    cout << "  Kruskal MST - corridors that must carry radar relays:\n";
    for (int i = 0; i < mstCount_; i++)
        cout << "    " << padLeft(to_string(i + 1), 2) << ". " << padRight(graph_.getSectorName(mstEdges_[i].a), 22)
             << " <-> " << padRight(graph_.getSectorName(mstEdges_[i].b), 22) << mstEdges_[i].w << " tick(s)\n";
    cout << "  Total coverage cost: " << totalCost_ << " ticks across " << mstCount_ << " corridors.\n";
    if (components_ > 1)
        cout << "  WARNING: network is split into " << components_
             << " parts - this is a spanning FOREST, not a tree.\n";
}

// Check if removing any selected edge disconnects the tree.
bool RadarMST::verifyConnectivity() {
    if (!computed_)
        computeMST();
    int n = graph_.getSectorCount();
    if (components_ != 1) {
        cout << "  Network already disconnected - nothing to verify.\n";
        return false;
    }
    bool everyEdgeNeeded = true;
    for (int skip = 0; skip < mstCount_; skip++) {
        UnionFind groups(n);
        for (int e = 0; e < mstCount_; e++)
            if (e != skip)
                groups.unite(mstEdges_[e].a, mstEdges_[e].b);
        bool splits = groups.setCount() > 1;
        cout << "    remove " << graph_.getSectorName(mstEdges_[skip].a) << " <-> "
             << graph_.getSectorName(mstEdges_[skip].b) << " : "
             << (splits ? "network DISCONNECTED (edge is required)" : "still connected (UNEXPECTED)") << "\n";
        if (!splits)
            everyEdgeNeeded = false;
    }
    cout << (everyEdgeNeeded ? "  VERIFIED: every MST edge is essential, so the tree is minimal.\n"
                             : "  VERIFICATION FAILED.\n");
    return everyEdgeNeeded;
}

// Module 10 - Game Loop and UI

// Threat groups from Table 5.
static const char* HIJACKERS[3][2] = {
    {"Dart Jet", "Political"}, {"Overflow Jet", "Criminal"}, {"Dangling Jet", "Unknown"}};
static const char* CYBERS[3][2] = {{"Phantom Root", "Radar Tampering"},
                                   {"Leak Air", "Communication Jamming"},
                                   {"Crack Heap", "Control Tower Intrusion"}};

GameEngine::~GameEngine() {
    destroySubsystems();
    delete[] aboutLines_;
    delete[] menuLines_;
    delete[] scenario_;
}

string GameEngine::pathFor(const string& file) const {
    string p = dataDir_;
    if (!p.empty() && p[p.size() - 1] != '/' && p[p.size() - 1] != '\\')
        p += '/';
    return p + file;
}

void GameEngine::loadStaticFiles() {
    board_.setFile(pathFor("leaderboard.txt"));
    rules_ = Rules();
    board_.loadRules(pathFor("rules.txt"), rules_);

    delete[] aboutLines_;
    aboutLines_ = nullptr;
    aboutCount_ = board_.loadTextLines(pathFor("about.txt"), aboutLines_);
    delete[] menuLines_;
    menuLines_ = nullptr;
    menuCount_ = board_.loadTextLines(pathFor("gamemenu.txt"), menuLines_);
    delete[] scenario_;
    scenario_ = nullptr;
    scenarioCount_ = board_.loadScenario(pathFor("scenario.txt"), scenario_);
    if (scenarioCount_ < 0)
        scenarioCount_ = 0;
}

// Fallback if airspace.txt cannot be loaded.
void GameEngine::buildDefaultAirspace(SpaceGraph& g) {
    g.addSector("Control Tower", SK_SECTOR);
    g.addSector("Air Segment", SK_SECTOR);
    g.addSector("Syntax Sector", SK_SECTOR);
    g.addSector("Cache Fly", SK_SECTOR);
    g.addSector("Alpha Tree", SK_SECTOR);
    g.addSector("Holding Pattern Delta", SK_SECTOR);
    g.addSector("Restricted Zone", SK_RESTRICTED);
    g.addSector("Runway 12", SK_EMERGENCY_RUNWAY);
    g.addSector("Runway 04", SK_RUNWAY);
    g.addSector("Runway 17", SK_RUNWAY);
    g.addSector("Runway 09", SK_EMERGENCY_RUNWAY);
    g.addCorridor("Control Tower", "Runway 12", 2);
    g.addCorridor("Control Tower", "Air Segment", 2);
    g.addCorridor("Control Tower", "Syntax Sector", 2);
    g.addCorridor("Control Tower", "Holding Pattern Delta", 1);
    g.addCorridor("Air Segment", "Runway 04", 1);
    g.addCorridor("Air Segment", "Cache Fly", 1);
    g.addCorridor("Cache Fly", "Runway 09", 1);
    g.addCorridor("Syntax Sector", "Runway 17", 1);
    g.addCorridor("Syntax Sector", "Alpha Tree", 2);
    g.addCorridor("Holding Pattern Delta", "Alpha Tree", 3);
    g.addCorridor("Alpha Tree", "Restricted Zone", 2);
}

void GameEngine::showRules() {
    cout << "\n==================== RULES ====================\n"
         << " Max ticks           : " << rules_.maxTicks << " (each tick = 30 simulated seconds)\n"
         << " Starting credibility: " << rules_.startCred << "  (cap " << rules_.maxCred << ")\n"
         << " Actions per turn    : " << rules_.actionsPerTurn << "\n"
         << " Wrong command       : -" << rules_.penWrong << " credibility\n"
         << " WIN:\n";
    for (int i = 0; i < rules_.winCount; i++)
        cout << "   - " << rules_.winText[i] << "\n";
    cout << " LOSE:\n";
    for (int i = 0; i < rules_.loseCount; i++)
        cout << "   - " << rules_.loseText[i] << "\n";
    cout << " Emergency windows (ticks): War " << rules_.warWindow << ", Hijack " << rules_.hijackWindow << ", Cyber "
         << rules_.cyberCorridorTicks << "/" << rules_.cyberTowerTicks << ", Fuel " << rules_.fuelWindow << ", Medical "
         << rules_.medicalWindow << ", Weather " << rules_.weatherWindow << ", Mechanical " << rules_.mechanicalWindow
         << ", Normal->Fuel " << rules_.normalWindow << "\n"
         << " Rewards  : landing +" << rules_.gainLanding << ", hijack +" << rules_.gainHijack << ", cyber +"
         << rules_.gainCyber << ", war +" << rules_.gainWar << ", missing located +" << rules_.gainMissing << "\n"
         << " Penalties: crash -" << rules_.penCrash << ", emergency on runway 04/17 -" << rules_.penWrongRunway
         << ", failed hijack -" << rules_.penFailHijack << ", failed cyber -" << rules_.penFailCyber << "\n"
         << "================================================\n";
}

void GameEngine::showAbout() {
    cout << "\n==================== ABOUT ====================\n";
    if (aboutCount_ > 0)
        for (int i = 0; i < aboutCount_; i++)
            cout << aboutLines_[i] << "\n";
    else
        cout
            << " MayDay-404 - Real-Time Console Aviation Simulator\n CL2001 Data Structures semester project (about.txt not found).\n";
    cout << "================================================\n";
}

void GameEngine::run() {
    loadStaticFiles();
    while (!quit_ && !inputClosed()) {
        cout << "\n============================================================\n"
             << "                  MAYDAY-404  MAIN MENU\n"
             << "============================================================\n"
             << "[1] New Game\n[2] View Leaderboard\n[3] About\n[4] Rules\n[5] Exit\n"
             << "============================================================\n";
        int choice;
        int status = readInputInt("Choice: ", choice);
        if (status == -1)
            break;
        if (status == 0) {
            cout << "  Invalid input. Please enter a number from 1 to 5.\n";
            continue;
        }
        switch (choice) {
            case 1: startNewGame(); break;
            case 2:
                board_.setFile(pathFor("leaderboard.txt"));
                board_.displayLeaderboard();
                break;
            case 3: showAbout(); break;
            case 4: showRules(); break;
            case 5: cout << "Goodbye, CRO. Safe skies!\n"; return;
            default: cout << "  Invalid choice. Please enter a number from 1 to 5.\n";
        }
    }
}

bool GameEngine::askCroName() {
    for (int attempt = 0; attempt < 5; attempt++) {
        string name;
        if (!readInputLine("Enter CRO name (use _ or . instead of spaces): ", name))
            return false;
        if (name.empty()) {
            cout << "  Name cannot be empty.\n";
            continue;
        }
        if (name.find(' ') != string::npos) {
            cout << "  Spaces are not allowed - use underscore (_) or dot (.) instead.\n";
            continue;
        }
        if (name.find('|') != string::npos) {
            cout << "  The '|' character is not allowed.\n";
            continue;
        }
        if (name.size() > 20) {
            cout << "  Name too long (max 20 characters).\n";
            continue;
        }
        croName_ = name;
        return true;
    }
    cout << "  Too many invalid names. Returning to main menu.\n";
    return false;
}

void GameEngine::buildSubsystems() {
    destroySubsystems();
    reg_ = new Registration();
    dispatch_ = new EmergencyLanding();
    history_ = new CommandHistory();
    bst_ = new BSTflight();
    avl_ = new AVLflight();
    graph_ = new SpaceGraph();
    if (!board_.loadAirspace(pathFor("airspace.txt"), *graph_)) {
        cout << "  Using the built-in default airspace.\n";
        delete graph_;
        graph_ = new SpaceGraph();
        buildDefaultAirspace(*graph_);
    }
    if (!graph_->validateNetwork(false))
        cout << "  [warning] airspace network breaks a rule of section 4.3.1 (see option 16).\n";
    radar_ = new RadarSweep(*graph_);
    router_ = new RouteFinder(*graph_);
    mst_ = new RadarMST(*graph_);
    board_.loadCrew(pathFor("crew.txt"), *reg_);
}

void GameEngine::destroySubsystems() {
    while (missingHead_ != nullptr) {
        MissingFlight* next = missingHead_->next;
        delete missingHead_;
        missingHead_ = next;
    }
    delete mst_;
    mst_ = nullptr;
    delete router_;
    router_ = nullptr;
    delete radar_;
    radar_ = nullptr;
    delete graph_;
    graph_ = nullptr;
    delete avl_;
    avl_ = nullptr; // Delete the trees before the registry.
    delete bst_;
    bst_ = nullptr;
    delete dispatch_;
    dispatch_ = nullptr;
    delete history_;
    history_ = nullptr;
    delete reg_;
    reg_ = nullptr;
}

void GameEngine::startNewGame() {
    loadStaticFiles();
    if (!askCroName())
        return;
    buildSubsystems();
    for (int i = 0; i < scenarioCount_; i++)
        scenario_[i].done = false;
    tick_ = 1;
    actionsLeft_ = 0;
    credibility_ = rules_.startCred;
    gameOver_ = won_ = quit_ = endTurnRequested_ = towerDegraded_ = towerBreachCounted_ = false;
    failureCause_ = "";
    flightsLanded_ = emergenciesResolved_ = crashes_ = hijacks_ = breaches_ = 0;
    loadInitialFlights();
    cout << "\nLoading scenario... " << reg_->getFlightCount() << " flights active. " << rules_.maxTicks
         << " ticks to survive.\n";
    playGame();
    finishGame();
    destroySubsystems();
    quit_ = false;
}

void GameEngine::loadInitialFlights() {
    Flight** list = nullptr;
    int n = board_.loadFlights(pathFor("flights.txt"), list);
    for (int i = 0; i < n; i++) {
        Flight* f = list[i];
        int sector = graph_->findSector(f->currentSector);
        if (sector < 0 || graph_->getSectorKind(sector) != SK_SECTOR)
            f->currentSector = "Control Tower";
        int runway = graph_->findSector(f->assignedRunway);
        if (runway < 0 || !graph_->isRunway(runway))
            f->assignedRunway = "";
        f->arrivalTick = tick_;
        f->emergencyStartTick = tick_;
        string pilot;
        if (reg_->getPilotFor(f->callsign, pilot))
            f->pilotName = pilot;
        else
            assignPilot(f);
        if (!registerFlight(f))
            cout << "  [warning] duplicate callsign skipped while loading flights.\n";
    }
    delete[] list; // The registry owns the flights now.
}

void GameEngine::finishGame() {
    bool win = won_ && !quit_;
    if (quit_ && failureCause_.empty())
        failureCause_ = "Exited to main menu";
    if (win)
        tick_ = rules_.maxTicks;
    cout << "\n============================================================\n"
         << "|                      MISSION REPORT                      |\n"
         << "============================================================\n"
         << "  CRO              : " << croName_ << "\n"
         << "  Result           : " << (win ? "WIN - all ticks survived" : "LOSE") << "\n";
    if (!win)
        cout << "  Failure cause    : " << failureCause_ << "\n";
    cout << "  Final credibility: " << credibility_ << "\n"
         << "  Ticks played     : " << tick_ << " / " << rules_.maxTicks << "\n"
         << "  Flights landed   : " << flightsLanded_ << "\n"
         << "  Emergencies solved: " << emergenciesResolved_ << "\n"
         << "  Crashes/Hijacks/Breaches: " << crashes_ << " / " << hijacks_ << " / " << breaches_ << "\n"
         << "============================================================\n";
    if (board_.saveResult(croName_, win ? "WIN" : "LOSE", credibility_, tick_, crashes_, hijacks_, breaches_))
        cout << "  Result appended to leaderboard.\n";
    cout << "  Returning to main menu...\n";
}

void GameEngine::adjustCred(int delta) {
    credibility_ += delta;
    if (credibility_ > rules_.maxCred)
        credibility_ = rules_.maxCred;
    if (credibility_ <= 0) {
        credibility_ = 0;
        failGame("Credibility reached zero");
    }
}

void GameEngine::wrongCommand(const string& reason) {
    int penalty = rules_.penWrong + (towerDegraded_ ? rules_.penTowerExtra : 0);
    cout << "  [WRONG COMMAND] " << reason << "  Credibility -" << penalty << "\n";
    if (history_)
        history_->logCommand(tick_, "WRONG", "", reason);
    adjustCred(-penalty);
}

void GameEngine::failGame(const string& cause) {
    if (gameOver_)
        return;
    gameOver_ = true;
    won_ = false;
    failureCause_ = cause;
    cout << "\n  *** MISSION FAILED: " << cause << " ***\n";
}

bool GameEngine::registerFlight(Flight* f) {
    if (!reg_->addFlight(f)) {
        delete f;
        return false;
    }
    bst_->insert(f);
    avl_->insert(f);
    dispatchInsert(f);
    return true;
}

// Only holding flights enter the landing queue or heap.
void GameEngine::dispatchInsert(Flight* f) {
    if (f->status == FS_HOLDING)
        dispatch_->insertByPriority(f);
}

// Remove from the registry last; it deletes the flight.
void GameEngine::retireFlight(Flight* f) {
    string callsign = f->callsign;
    dispatch_->removeFlight(f);
    bst_->remove(callsign);
    avl_->remove(callsign);
    reg_->removeFlight(callsign);
}

bool GameEngine::assignRoute(Flight* f, int runwayIdx, string& error) {
    int source = graph_->findSector(f->currentSector);
    if (source < 0) {
        error = "flight is in an unknown sector";
        return false;
    }
    Route r = router_->findFastestRoute(source, runwayIdx);
    if (!r.found || r.length < 2) {
        error = "no open corridor path from " + f->currentSector + " to " + graph_->getSectorName(runwayIdx);
        return false;
    }
    for (int i = 0; i < MAX_ROUTE_LEN; i++)
        f->route[i] = (i < r.length) ? r.path[i] : -1;
    f->routeLen = r.length;
    f->routeIdx = 0;
    f->hopTicksLeft = graph_->getWeight(r.path[0], r.path[1]);
    f->assignedRunway = graph_->getSectorName(runwayIdx);
    f->status = FS_CLEARED;
    return true;
}

void GameEngine::landFlight(Flight* f) {
    string callsign = f->callsign, runway = f->assignedRunway;
    int runwayIdx = graph_->findSector(runway);
    bool wasEmergency = f->priorityLevel >= PR_FUEL && f->priorityLevel <= PR_MECHANICAL;
    cout << "  " << callsign << " landed safely on " << runway << ". LANDED.\n";
    if (wasEmergency) {
        emergenciesResolved_++;
        if (!graph_->isEmergencyRunway(runwayIdx)) {
            cout << "  Emergency landing on a non-emergency runway! Credibility -" << rules_.penWrongRunway << "\n";
            adjustCred(-rules_.penWrongRunway);
        }
    }
    flightsLanded_++;
    int before = credibility_;
    adjustCred(rules_.gainLanding);
    cout << "  Credibility +" << (credibility_ - before) << " -> " << credibility_ << "\n";
    history_->logCommand(tick_, "LANDED", callsign, "on " + runway);
    retireFlight(f);
}

void GameEngine::crashFlight(Flight* f, const string& why) {
    cout << "\n  *** SQUAWK 7700 *** " << f->callsign << " CRASHED (" << why << ")\n";
    crashes_++;
    history_->logCommand(tick_, "CRASH", f->callsign, why);
    adjustCred(-rules_.penCrash);
    failGame("Crash: " + f->callsign + " (" + why + ")");
}

void GameEngine::assignPilot(Flight* f) {
    string name;
    int pilots = reg_->countPilots();
    if (pilots > 0 && reg_->getCrewNameAt(randomInt(0, pilots - 1), name, true))
        f->pilotName = name;
    else
        f->pilotName = "Capt. Unknown";
}

int GameEngine::windowFor(int priority) const {
    switch (priority) {
        case PR_WAR: return rules_.warWindow;
        case PR_HIJACK: return rules_.hijackWindow;
        case PR_CYBER: return rules_.cyberCorridorTicks;
        case PR_FUEL: return rules_.fuelWindow;
        case PR_MEDICAL: return rules_.medicalWindow;
        case PR_WEATHER: return rules_.weatherWindow;
        case PR_MECHANICAL: return rules_.mechanicalWindow;
        default: return rules_.normalWindow;
    }
}

int GameEngine::ticksRemaining(const Flight* f) const {
    return windowFor(f->priorityLevel) - (tick_ - f->emergencyStartTick);
}

int GameEngine::resolveSector(const string& text) const {
    string t = trim(text);
    int index;
    if (toInt(t, index))
        return (index >= 0 && index < graph_->getSectorCount()) ? index : -1;
    return graph_->findSector(replaceChar(t, '_', ' '));
}

int GameEngine::resolveRunway(const string& text) const {
    string t = replaceChar(trim(text), '_', ' ');
    int number;
    if (toInt(t, number) && number >= 0 && number <= 99)
        t = "Runway " + twoDigits(number);
    int index = graph_->findSector(t);
    return (index >= 0 && graph_->isRunway(index)) ? index : -1;
}

// Pick a sector with a reachable emergency runway.
int GameEngine::pickFeasibleSector(int priority, int window) const {
    int n = graph_->getSectorCount();
    for (int tries = 0; tries < 40; tries++) {
        int s = randomInt(0, n - 1);
        if (graph_->getSectorKind(s) != SK_SECTOR)
            continue;
        if (priority == PR_NORMAL || priority == PR_HIJACK || priority == PR_CYBER)
            return s;
        Route r = router_->findNearestRunway(s, true);
        if (r.found && r.totalCost <= window - 1)
            return s;
    }
    int tower = graph_->findSector("Control Tower");
    return tower >= 0 ? tower : 0;
}

MissingFlight* GameEngine::findMissing(const string& name) const {
    for (MissingFlight* m = missingHead_; m != nullptr; m = m->next)
        if (equalsIgnoreCase(m->name, name))
            return m;
    return nullptr;
}

// Scheduled events

void GameEngine::spawnScheduledEvents() {
    bool headerShown = false;
    for (int i = 0; i < scenarioCount_; i++) {
        if (scenario_[i].done || scenario_[i].tick > tick_)
            continue;
        if (!headerShown) {
            cout << "\n  --- Incoming traffic, tick " << tick_ << " ---\n";
            headerShown = true;
        }
        scenario_[i].done = true;
        spawnFromEvent(scenario_[i]);
        if (gameOver_)
            return;
    }
}

// Missing flights stay outside the registry.
void GameEngine::spawnMissing(const ScenarioEvent& e) {
    MissingFlight* m = new MissingFlight();
    m->name = e.callsign;
    int sector = resolveSector(e.sector);
    m->lastKnownSector = (sector >= 0) ? graph_->getSectorName(sector) : string("Control Tower");
    m->tickWindow = e.fuel;
    m->credThreshold = e.passengers;
    m->spawnTick = tick_;
    m->next = missingHead_;
    missingHead_ = m;
    cout << "  *** SQUAWK 7600 *** " << m->name << " has gone silent. Last known sector: " << m->lastKnownSector << "\n"
         << "  MISSING FLIGHT | search window: " << m->tickWindow
         << " ticks | option [19] needs credibility >= " << m->credThreshold << "\n";
}

void GameEngine::spawnFromEvent(ScenarioEvent& e) {
    if (e.type == "MISSING") {
        spawnMissing(e);
        return;
    }

    int priority = PR_NORMAL;
    if (e.type == "FUEL")
        priority = PR_FUEL;
    else if (e.type == "MEDICAL")
        priority = PR_MEDICAL;
    else if (e.type == "WEATHER")
        priority = PR_WEATHER;
    else if (e.type == "MECHANICAL")
        priority = PR_MECHANICAL;
    else if (e.type == "HIJACK")
        priority = PR_HIJACK;
    else if (e.type == "CYBER")
        priority = PR_CYBER;
    else if (e.type == "WAR")
        priority = PR_WAR;

    if (reg_->findFlight(e.callsign) != nullptr) {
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
    f->arrivalTick = tick_;
    f->emergencyStartTick = tick_;

    // Use the specified sector or choose a fallback.
    int sector = (e.sector == "*" || e.sector == "-") ? -1 : resolveSector(e.sector);
    if (sector < 0) {
        if (priority == PR_WAR)
            sector = graph_->findSector("Restricted Zone");
        if (sector < 0)
            sector = pickFeasibleSector(priority, windowFor(priority));
    }
    f->currentSector = graph_->getSectorName(sector);

    // Use the nearest runway if none is specified.
    int runway = resolveRunway(e.runway);
    if (runway < 0) {
        Route r = router_->findNearestRunway(sector, priority != PR_NORMAL);
        if (!r.found)
            r = router_->findNearestRunway(sector, false);
        if (r.found)
            runway = r.path[r.length - 1];
    }
    f->assignedRunway = (runway >= 0) ? graph_->getSectorName(runway) : string("");

    int pick = randomInt(0, 2);
    bool randomThreat = (e.threat == "*" || e.threat == "-");
    if (priority == PR_HIJACK)
        f->threatName = randomThreat ? string(HIJACKERS[pick][0]) + " (" + HIJACKERS[pick][1] + " motive)" : e.threat;
    if (priority == PR_CYBER)
        f->threatName = randomThreat ? string(CYBERS[pick][0]) + " (" + CYBERS[pick][1] + ")" : e.threat;
    if (priority == PR_WAR)
        f->threatName = randomThreat ? string("NullAir hostile") : e.threat;

    // Choose a corridor between two regular sectors.
    if (priority == PR_CYBER) {
        int endA[64], endB[64], options = 0, n = graph_->getSectorCount();
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n && options < 64; j++)
                if (graph_->getSectorKind(i) == SK_SECTOR && graph_->getSectorKind(j) == SK_SECTOR &&
                    graph_->getRawWeight(i, j) > 0) {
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

    // Save the details before registerFlight can delete the flight.
    string callsign = f->callsign, type = f->aircraftType, sectorName = f->currentSector;
    string threat = f->threatName, pilot = f->pilotName;
    int a = f->corridorA, b = f->corridorB;
    if (!registerFlight(f))
        return;

    switch (priority) {
        case PR_HIJACK:
            cout << "  *** MAYDAY MAYDAY MAYDAY ***\n  " << callsign << ": \"Mayday, Mayday, Mayday, this is "
                 << callsign
                 << ", suspected hijack, squawking 7500. Request immediate assistance.\"\n  THREAT: " << threat
                 << " | PRIORITY: HIJACK (Level 2) | WINDOW: " << rules_.hijackWindow
                 << " ticks | Sector: " << sectorName << "\n";
            break;
        case PR_WAR:
            cout << "  *** CHECK SIX *** Bandit confirmed: " << callsign << " (" << type << ", pilot " << pilot
                 << ") entering " << sectorName << ".\n  PRIORITY: WAR (Level 1) | WINDOW: " << rules_.warWindow
                 << " ticks | use [07] clear or [09] intercept\n";
            break;
        case PR_CYBER:
            cout << "  *** CYBER ALERT *** " << threat << " is attacking " << callsign << "'s link.\n  Corridor "
                 << (a >= 0 ? graph_->getSectorName(a) + " <-> " + graph_->getSectorName(b) : string("(none)"))
                 << " is DEGRADED. Counter with [11] within " << rules_.cyberCorridorTicks
                 << " ticks or it is disabled; tower falls at " << rules_.cyberTowerTicks << ".\n";
            break;
        case PR_FUEL:
            cout << "  *** PAN-PAN PAN-PAN PAN-PAN *** " << callsign << ": \"Bingo fuel, request immediate landing.\" ("
                 << sectorName << ") WINDOW: " << rules_.fuelWindow << " ticks\n";
            break;
        case PR_MEDICAL:
            cout << "  *** MAYDAY MAYDAY MAYDAY *** " << callsign << ": \"Onboard medical emergency, " << type << " in "
                 << sectorName << ".\" WINDOW: " << rules_.medicalWindow << " ticks\n";
            break;
        case PR_WEATHER:
            cout << "  *** PAN-PAN PAN-PAN PAN-PAN *** " << callsign << ": \"Weather diversion needed, " << sectorName
                 << ".\" Reroute with [08] within " << rules_.weatherWindow << " ticks\n";
            break;
        case PR_MECHANICAL:
            cout << "  *** SQUAWK 7700 *** " << callsign << ": \"Engine failure in " << sectorName
                 << ".\" WINDOW: " << rules_.mechanicalWindow << " ticks\n";
            break;
        default:
            cout << "  " << callsign << " (" << type << ") enters airspace at " << sectorName << ", routine arrival.\n";
    }
}

// Turn simulation

void GameEngine::advanceTick() {
    cout << "\n[End of turn - simulation advancing]\nTICK " << (tick_ + 1 > rules_.maxTicks ? tick_ : tick_ + 1)
         << " / " << rules_.maxTicks << "\nSimulation advance:\n";
    moveFlights();
    if (!gameOver_)
        processEscalations();
    if (!gameOver_)
        checkMissingFlights();
    if (gameOver_)
        return;
    if (tick_ >= rules_.maxTicks) {
        won_ = true;
        gameOver_ = true;
        return;
    }
    tick_++;
    spawnScheduledEvents();
}

// Try another route when a corridor closes.
void GameEngine::replanFlight(Flight* f) {
    string error;
    int runway = graph_->findSector(f->assignedRunway);
    if (runway >= 0 && assignRoute(f, runway, error)) {
        cout << "  " << f->callsign << " re-vectored: corridor closed, new route to " << f->assignedRunway << ".\n";
        return;
    }
    int source = graph_->findSector(f->currentSector);
    Route r = router_->findNearestRunway(source, false);
    if (r.found && assignRoute(f, r.path[r.length - 1], error)) {
        cout << "  " << f->callsign << " diverted to " << f->assignedRunway << ".\n";
        return;
    }
    f->status = FS_HOLDING;
    f->routeLen = 0;
    f->routeIdx = 0;
    dispatchInsert(f);
    cout << "  " << f->callsign << ": no open route - entering Holding Pattern.\n";
}

void GameEngine::moveFlights() {
    int n = reg_->getFlightCount();
    if (n == 0) {
        cout << "  (no active flights)\n";
        return;
    }

    // Copy flight pointers before landings remove them from the list.
    Flight** flights = new Flight*[n];
    int* oldFuel = new int[n];
    int count = 0;
    for (Flight* f = reg_->head(); f != nullptr && count < n; f = f->next) {
        flights[count] = f;
        oldFuel[count] = f->fuelRemaining;
        count++;
    }

    reg_->updateAllFlights();

    for (int i = 0; i < count; i++) {
        Flight* f = flights[i];
        cout << "  " << f->callsign << " fuel " << twoDigits(oldFuel[i]) << " -> " << twoDigits(f->fuelRemaining)
             << "\n";
        if (f->status != FS_CLEARED)
            continue;

        for (int s = f->routeIdx; s < f->routeLen - 1; s++)
            if (graph_->getWeight(f->route[s], f->route[s + 1]) < 0) {
                replanFlight(f);
                break;
            }
        if (f->status != FS_CLEARED)
            continue;

        f->hopTicksLeft--;
        if (f->hopTicksLeft <= 0) {
            string from = graph_->getSectorName(f->route[f->routeIdx]);
            f->routeIdx++;
            f->currentSector = graph_->getSectorName(f->route[f->routeIdx]);
            cout << "  " << f->callsign << " traversed " << from << " -> " << f->currentSector << ".\n";
            if (f->routeIdx >= f->routeLen - 1) {
                landFlight(f);
                flights[i] = nullptr;
                continue;
            }
            f->hopTicksLeft = graph_->getWeight(f->route[f->routeIdx], f->route[f->routeIdx + 1]);
        }
    }
    for (int i = 0; i < count && !gameOver_; i++) // Flights that run out of fuel before landing crash.
        if (flights[i] != nullptr && flights[i]->fuelRemaining <= 0)
            crashFlight(flights[i], "out of fuel");
    delete[] flights;
    delete[] oldFuel;
}

void GameEngine::processEscalations() {
    int n = reg_->getFlightCount();
    if (n == 0)
        return;
    Flight** flights = new Flight*[n];
    int count = 0;
    for (Flight* f = reg_->head(); f != nullptr && count < n; f = f->next)
        flights[count++] = f;

    for (int i = 0; i < count && !gameOver_; i++) {
        Flight* f = flights[i];
        int elapsed = tick_ - f->emergencyStartTick + 1;
        switch (f->priorityLevel) {
            case PR_WAR:
                if (elapsed >= rules_.warWindow) {
                    breaches_++;
                    failGame("War failure: hostile " + f->callsign + " was not cleared or intercepted");
                }
                break;
            case PR_HIJACK:
                if (elapsed >= rules_.hijackWindow) {
                    hijacks_++;
                    adjustCred(-rules_.penFailHijack);
                    failGame("Hijack succeeded: " + f->callsign + " was not intercepted in time");
                }
                break;
            case PR_CYBER: {
                // Stage 1: corridor disabled. Stage 2: tower degraded.
                int stage = f->cyberStage;
                if (elapsed >= rules_.cyberCorridorTicks && stage < 1) {
                    stage = 1;
                    cout << "  CYBER: " << f->callsign << " attack not countered - corridor DISABLED.\n";
                }
                if (elapsed >= rules_.cyberTowerTicks && f->cyberStage < 2 && stage < 2) {
                    stage = 2;
                    cout << "  CYBER: Control Tower DEGRADED - routing costs 2 actions, penalties +"
                         << rules_.penTowerExtra << ".\n";
                    if (!towerBreachCounted_) {
                        towerBreachCounted_ = true;
                        breaches_++;
                        adjustCred(-rules_.penFailCyber);
                    }
                    if (rules_.cyberTowerFatal)
                        failGame("Cyber breach: Control Tower taken down");
                }
                if (stage != f->cyberStage) {
                    f->cyberStage = stage;
                    recomputeCyberEffects();
                }
                break;
            }
            case PR_FUEL:
                if (elapsed >= rules_.fuelWindow)
                    crashFlight(f, "low-fuel emergency not landed in time");
                break;
            case PR_MEDICAL:
                if (elapsed >= rules_.medicalWindow) {
                    cout << "  PASSENGER CASUALTY aboard " << f->callsign
                         << " (medical emergency ignored). Credibility -" << rules_.penMedical << "\n";
                    history_->logCommand(tick_, "CASUALTY", f->callsign, "medical window expired");
                    retireFlight(f);
                    adjustCred(-rules_.penMedical);
                }
                break;
            case PR_WEATHER:
                if (elapsed >= rules_.weatherWindow)
                    crashFlight(f, "weather diversion not rerouted");
                break;
            case PR_MECHANICAL:
                if (elapsed >= rules_.mechanicalWindow)
                    crashFlight(f, "mechanical failure not landed in time");
                break;
            case PR_NORMAL:
                // Promote overdue holding flights to fuel emergencies.
                if (f->status == FS_HOLDING && elapsed >= rules_.normalWindow && f->airline != "NullAir") {
                    dispatch_->removeFlight(f);
                    f->priorityLevel = PR_FUEL;
                    f->emergencyStartTick = tick_ + 1;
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

// Check missing-flight deadlines.
void GameEngine::checkMissingFlights() {
    for (MissingFlight* m = missingHead_; m != nullptr && !gameOver_; m = m->next) {
        if (m->located)
            continue;
        int elapsed = tick_ - m->spawnTick + 1;
        if (elapsed >= m->tickWindow) {
            breaches_++;
            cout << "  HIJACK-STYLE ALARM: " << m->name << " drifted into the Restricted Zone!\n";
            failGame("Restricted Zone breach: missing flight " + m->name + " was not located in time");
        }
    }
}

// Reapply effects from active cyber attacks.
void GameEngine::recomputeCyberEffects() {
    graph_->enableAllCorridors();
    towerDegraded_ = false;
    for (Flight* f = reg_->head(); f != nullptr; f = f->next)
        if (f->priorityLevel == PR_CYBER && !f->resolved) {
            if (f->cyberStage >= 1 && f->corridorA >= 0)
                graph_->setCorridorEnabled(f->corridorA, f->corridorB, false);
            if (f->cyberStage >= 2)
                towerDegraded_ = true;
        }
}

// Game screens

static void boxLine(const string& text) {
    cout << "| " << padRight(text, 56) << " |\n";
}

void GameEngine::displayState() const {
    int seconds = (tick_ - 1) * 30;
    string actions = to_string(rules_.actionsPerTurn);
    cout << "\n+----------------------------------------------------------+\n";
    boxLine("TICK " + twoDigits(tick_) + " / " + to_string(rules_.maxTicks) + " | Time: " + twoDigits(seconds / 60) +
            ":" + twoDigits(seconds % 60) + " | Actions: " + actions + "/" + actions);
    boxLine("Credibility: " + to_string(credibility_) + " | Active Flights: " + to_string(reg_->getFlightCount()) +
            " | Pending Emerg: " + to_string(dispatch_->emergencyCount()));
    if (towerDegraded_)
        boxLine("!! TOWER DEGRADED: routing costs 2 actions, penalties +5 !!");
    cout << "+----------------------------------------------------------+\n";
    displayRadar();
}

void GameEngine::displayRadar() const {
    cout << "RADAR\n";
    if (reg_->getFlightCount() == 0)
        cout << "  (sky is clear)\n";
    for (Flight* f = reg_->head(); f != nullptr; f = f->next) {
        cout << "  [" << f->currentSector << "] " << f->callsign << " " << f->aircraftType << " -> "
             << (f->assignedRunway.empty() ? string("(no runway yet)") : f->assignedRunway) << " | fuel "
             << f->fuelRemaining << " | " << (f->status == FS_CLEARED ? "CLEARED" : "HOLDING");
        if (f->priorityLevel < PR_NORMAL)
            cout << " | " << priorityName(f->priorityLevel) << " T-" << ticksRemaining(f);
        if (f->fuelRemaining <= 3)
            cout << " | LOW FUEL!";
        cout << " | " << f->pilotName << "\n";
    }
    for (MissingFlight* m = missingHead_; m != nullptr; m = m->next)
        if (!m->located)
            cout << "  [LOST] " << m->name << " last seen " << m->lastKnownSector << " | window T-"
                 << (m->tickWindow - (tick_ - m->spawnTick)) << " | needs cred >= " << m->credThreshold << "\n";
}

void GameEngine::showGameMenu() const {
    cout << "\n------------------------- GAME MENU -------------------------\n";
    if (menuCount_ > 0)
        for (int i = 0; i < menuCount_; i++)
            cout << menuLines_[i] << "\n";
    else
        cout
            << "(gamemenu.txt not found)\n[01] Register Aircraft   [02] Register Crew   [03] Search Flight   [04] Add Normal\n"
               "[05] Add Emergency   [06] Next Landing   [07] Clear   [08] Reroute   [09] Intercept   [10] Escalate\n"
               "[11] Counter Cyber   [12] Undo   [13] Pending   [14] Crew   [15] Flights   [16] Airspace   [17] BFS\n"
               "[18] DFS   [19] Missing Search   [20] Fastest Route   [21] MST   [22] BST vs AVL   [23] End Turn   [24] Exit\n";
    cout << "-------------------------------------------------------------\n";
}

// Game loop
static void clearScreen() {
    int result = system("cls");
    (void)result;
}
void GameEngine::playGame() {
    spawnScheduledEvents();
    while (!gameOver_ && !quit_) {
        clearScreen();
        displayState();
        showGameMenu();
        actionsLeft_ = rules_.actionsPerTurn;
        endTurnRequested_ = false;
        while (actionsLeft_ > 0 && !endTurnRequested_ && !gameOver_ && !quit_) {
            cout << "Actions left: " << actionsLeft_ << "/" << rules_.actionsPerTurn
                 << "  ('?' shows the menu, 23 ends the turn)\n";
            string line;
            if (!readInputLine("Choice: ", line)) {
                quit_ = true;
                failureCause_ = "Input stream closed";
                break;
            }
            if (line.empty())
                continue;
            if (line == "?") {
                showGameMenu();
                continue;
            }
            int choice;
            if (!toInt(line, choice)) {
                wrongCommand("Invalid menu choice '" + line + "'");
                continue;
            }
            handleChoice(choice);
        }
        if (gameOver_ || quit_)
            break;
        if (!endTurnRequested_)
            cout << "\n[All actions used - the turn ends automatically]\n";
        advanceTick();
        if (!gameOver_)
            ask("\nPress Enter to continue...");
    }
}
// Module 10 - Menu Commands
// Commands 07-11 save a snapshot for undo.

void GameEngine::handleChoice(int choice) {
    if (choice < 1 || choice > 24) {
        wrongCommand("Invalid menu choice " + to_string(choice));
        return;
    }

    bool isFree =
        (choice == 13 || choice == 14 || choice == 15 || choice == 16 || choice == 22 || choice == 23 || choice == 24);
    bool isRouting = (choice == 6 || choice == 7 || choice == 8 || choice == 20);
    int cost = isFree ? 0 : 1;
    if (isRouting && towerDegraded_)
        cost = 2;
    if (cost > actionsLeft_) {
        cout << "  Not enough actions: this command costs " << cost << " (tower degraded). Use [23] to end the turn.\n";
        return;
    }

    CmdResult result = CMD_OK;
    switch (choice) {
        case 1: result = cmdRegisterAircraft(0); break;
        case 2: result = cmdRegisterCrew(); break;
        case 3: result = cmdSearchFlight(); break;
        case 4: result = cmdRegisterAircraft(1); break;
        case 5: result = cmdRegisterAircraft(2); break;
        case 6: result = cmdProcessNext(); break;
        case 7: result = cmdClearFlight(); break;
        case 8: result = cmdReroute(); break;
        case 9: result = cmdIntercept(); break;
        case 10: result = cmdEscalate(); break;
        case 11: result = cmdCounterCyber(); break;
        case 12: result = cmdUndo(); break;
        case 13: dispatch_->displayPending(); break;
        case 14: reg_->displayAllCrew(); break;
        case 15:
            reg_->displayAllFlights();
            cout << "Manifest (BST in-order, alphabetical):\n";
            bst_->inorderTraversal();
            reg_->displayHashStats();
            history_->displayHistory(5);
            break;
        case 16: cmdDisplayAirspace(); break;
        case 17: result = cmdBfs(); break;
        case 18: result = cmdDfs(); break;
        case 19: result = cmdMissingSearch(); break;
        case 20: result = cmdFastestRoute(); break;
        case 21: result = cmdMst(); break;
        case 22: cmdCompareTrees(); break;
        case 23:
            endTurnRequested_ = true;
            cout << "  Ending turn...\n";
            break;
        case 24: {
            string answer = ask("  Exiting counts as a LOSS with your current score. Confirm (y/n): ");
            if (equalsIgnoreCase(answer, "y")) {
                quit_ = true;
                failureCause_ = "Exited to main menu";
            }
            break;
        }
    }
    if (result == CMD_OK)
        actionsLeft_ -= cost;
    if (inputClosed()) {
        quit_ = true;
        failureCause_ = "Input stream closed";
    }
}

void GameEngine::settleThreat(Flight* f, int gain) {
    dispatch_->removeFlight(f);
    f->resolved = true;
    f->priorityLevel = PR_NORMAL;
    f->status = FS_HOLDING;
    f->routeLen = 0;
    f->routeIdx = 0;
    f->hopTicksLeft = 0;
    f->emergencyStartTick = tick_;
    dispatchInsert(f);
    int before = credibility_;
    adjustCred(gain);
    emergenciesResolved_++;
    history_->setTopDeltas(credibility_ - before, 1); // Save reward changes for undo.
    cout << "  Credibility +" << (credibility_ - before) << " -> " << credibility_ << "\n";
}

void GameEngine::clearFlightCore(Flight* f, int runwayIdx, const char* snapshotAction) {
    if (snapshotAction)
        history_->pushSnapshot(f, snapshotAction);
    dispatch_->removeFlight(f);
    string error;
    assignRoute(f, runwayIdx, error);
    if (snapshotAction)
        history_->setTopDeltas(0, 0);
    string runway = graph_->getSectorName(runwayIdx);
    cout << "  CRO: \"" << f->callsign << ", vector " << graph_->getSectorName(f->route[1]) << ", cleared for landing "
         << runway << ".\"\n"
         << "  " << f->callsign << ": \"Wilco, cleared " << runway << ", " << f->callsign << ".\"  (Roger)\n";
}

// [01] Full registration, [04] Normal, [05] Emergency
CmdResult GameEngine::cmdRegisterAircraft(int mode) {
    string airline = "BlackBox", origin = "Unknown", destination = "BitLand";
    int passengers = 100, fuel = 15, priority = PR_NORMAL;

    string callsign = toUpper(ask("Callsign: "));
    if (callsign.empty() || callsign.find(' ') != string::npos || callsign.find('|') != string::npos) {
        wrongCommand("callsign must be non-empty without spaces");
        return CMD_WRONG;
    }
    if (reg_->findFlight(callsign) != nullptr) {
        wrongCommand("callsign " + callsign + " is already registered");
        return CMD_WRONG;
    }

    string type = ask("Aircraft type: ");
    if (type.empty())
        type = "Unknown";
    if (mode == 0) {
        string text;
        text = ask("Airline: ");
        if (!text.empty())
            airline = text;
        text = ask("Origin: ");
        if (!text.empty())
            origin = text;
        text = ask("Destination: ");
        if (!text.empty())
            destination = text;
        if (readInputInt("Passenger count: ", passengers) != 1 || passengers < 0) {
            wrongCommand("invalid passenger count");
            return CMD_WRONG;
        }
        if (readInputInt("Fuel remaining (ticks): ", fuel) != 1 || fuel < 1) {
            wrongCommand("invalid fuel value");
            return CMD_WRONG;
        }
    }

    string sectorText = ask("Current sector (name or index): ");
    int sector = resolveSector(sectorText);
    if (sector < 0 || graph_->isRunway(sector)) {
        wrongCommand("sector '" + sectorText + "' does not exist or is a runway");
        return CMD_WRONG;
    }
    string runwayText = ask("Runway (e.g. 17): ");
    int runway = resolveRunway(runwayText);
    if (runway < 0) {
        wrongCommand("runway '" + runwayText + "' does not exist");
        return CMD_WRONG;
    }

    if (mode == 0 || mode == 2) {
        int highest = (mode == 2) ? 8 : 9;
        int status = readInputInt(
            "Priority (1=War 2=Hijack 3=Cyber 4=Missing 5=Fuel 6=Medical 7=Weather 8=Mech 9=Normal): ", priority);
        if (status != 1 || priority < 1 || priority > highest || priority == PR_MISSING) {
            wrongCommand("invalid priority level");
            return CMD_WRONG;
        }
    }

    Flight* f = new Flight();
    f->callsign = callsign;
    f->aircraftType = type;
    f->airline = airline;
    f->origin = origin;
    f->destination = destination;
    f->passengerCount = passengers;
    f->fuelRemaining = fuel;
    f->currentSector = graph_->getSectorName(sector);
    f->assignedRunway = graph_->getSectorName(runway);
    f->priorityLevel = priority;
    f->arrivalTick = tick_;
    f->emergencyStartTick = tick_;
    assignPilot(f);
    if (!registerFlight(f)) {
        wrongCommand("registry is full");
        return CMD_WRONG;
    }

    cout << "  Registered " << callsign << " (" << type << ") in " << graph_->getSectorName(sector) << ", priority "
         << priority << " " << priorityName(priority) << ". Added to the "
         << (priority == PR_NORMAL ? "normal queue" : "emergency heap") << ", hash table, BST and AVL.\n";
    history_->logCommand(tick_, "REGISTER", callsign, priorityName(priority));
    return CMD_OK;
}

// [02] Register crew
CmdResult GameEngine::cmdRegisterCrew() {
    string id = ask("Employee ID: ");
    if (id.empty() || id.find('|') != string::npos || reg_->crewIdExists(id)) {
        wrongCommand("employee id empty or already used");
        return CMD_WRONG;
    }
    string name = ask("Name: ");
    if (name.empty() || name.find('|') != string::npos) {
        wrongCommand("name cannot be empty");
        return CMD_WRONG;
    }

    string role = ask("Role (Pilot / Co-Pilot / Cabin Crew): ");
    if (equalsIgnoreCase(role, "pilot"))
        role = "Pilot";
    else if (equalsIgnoreCase(role, "co-pilot"))
        role = "Co-Pilot";
    else if (equalsIgnoreCase(role, "cabin crew") || equalsIgnoreCase(role, "cabin_crew"))
        role = "Cabin Crew";
    else {
        wrongCommand("role must be Pilot, Co-Pilot or Cabin Crew");
        return CMD_WRONG;
    }

    string callsign = toUpper(ask("Assigned callsign ('-' for none): "));
    if (callsign != "-" && reg_->findFlight(callsign) == nullptr) {
        wrongCommand("callsign " + callsign + " is not an active flight");
        return CMD_WRONG;
    }
    reg_->addCrew(id, name, role, callsign);
    cout << "  Crew member " << name << " (" << role << ") registered.\n";
    history_->logCommand(tick_, "REGISTER_CREW", callsign, name);
    return CMD_OK;
}

// [03] Search flight
CmdResult GameEngine::cmdSearchFlight() {
    string callsign = toUpper(ask("Callsign to search: "));
    Flight* f = reg_->findFlight(callsign);
    if (!f) {
        wrongCommand("flight " + callsign + " does not exist");
        return CMD_WRONG;
    }
    cout << "  Found via hash table in " << reg_->lookupProbes(callsign)
         << " probe(s) (AVL index agrees: " << (avl_->search(callsign) == f ? "yes" : "NO") << ").\n";
    printFlightHeader();
    printFlightLine(f);
    cout << "  Airline " << f->airline << " | " << f->origin << " -> " << f->destination << " | pax "
         << f->passengerCount << " | pilot " << f->pilotName << (f->threatName.empty() ? "" : " | threat ")
         << f->threatName << "\n";
    history_->logCommand(tick_, "SEARCH", callsign);
    return CMD_OK;
}

// [06] Process next landing
CmdResult GameEngine::cmdProcessNext() {
    Flight* f = dispatch_->peekNextLanding();
    if (!f) {
        cout << "  No pending arrivals.\n";
        return CMD_NOCOST;
    }

    // Some emergencies require a different command.
    if (!f->resolved && f->priorityLevel <= PR_CYBER) {
        cout << "  Next in line is " << f->callsign << " (" << priorityName(f->priorityLevel)
             << ") - it cannot be landed yet: use ["
             << (f->priorityLevel == PR_CYBER ? "11] Counter Cyber" : "09] Intercept") << ".\n";
        return CMD_NOCOST;
    }
    if (!f->resolved && f->priorityLevel == PR_WEATHER) {
        cout << "  Next in line is " << f->callsign << " (WEATHER) - reroute it with [08].\n";
        return CMD_NOCOST;
    }

    int runway = graph_->findSector(f->assignedRunway);
    int source = graph_->findSector(f->currentSector);
    Route r = (runway >= 0) ? router_->findFastestRoute(source, runway) : Route();
    if (!r.found) {
        bool emergency = f->priorityLevel >= PR_FUEL && f->priorityLevel <= PR_MECHANICAL;
        r = router_->findNearestRunway(source, emergency);
        if (!r.found)
            r = router_->findNearestRunway(source, false);
        if (!r.found) {
            cout << "  " << f->callsign << " has no reachable runway right now.\n";
            return CMD_NOCOST;
        }
        runway = r.path[r.length - 1];
    }
    f = dispatch_->nextLanding();
    cout << "  Processing next landing: " << f->callsign << " (" << priorityName(f->priorityLevel) << ")\n";
    clearFlightCore(f, runway, nullptr); // Option 06 cannot be undone.
    history_->logCommand(tick_, "PROCESS_NEXT", f->callsign, "to " + graph_->getSectorName(runway));
    return CMD_OK;
}

// [07] Clear flight
CmdResult GameEngine::cmdClearFlight() {
    string callsign = toUpper(ask("Callsign: "));
    Flight* f = reg_->findFlight(callsign);
    if (!f) {
        wrongCommand("flight " + callsign + " does not exist");
        return CMD_WRONG;
    }
    string runwayText = ask("Runway: ");
    int runway = resolveRunway(runwayText);
    if (runway < 0) {
        wrongCommand("runway '" + runwayText + "' does not exist");
        return CMD_WRONG;
    }

    if (f->priorityLevel == PR_WAR && !f->resolved) { // Clearing a war aircraft resolves the threat.
        history_->pushSnapshot(f, "CLEAR(war)");
        cout << "  Tally! CRO: \"" << callsign << ", you are cleared out of BitLand airspace.\" Bandit neutralised.\n";
        settleThreat(f, rules_.gainWar);
        history_->logCommand(tick_, "CLEAR", callsign, "war aircraft cleared");
        return CMD_OK;
    }
    if (f->priorityLevel == PR_HIJACK && !f->resolved) {
        wrongCommand("clearing a hijacked aircraft escalates the emergency - use [09] Intercept");
        return CMD_WRONG;
    }
    if (f->priorityLevel == PR_CYBER && !f->resolved) {
        wrongCommand(callsign + " is under cyber attack - use [11] Counter Cyber first");
        return CMD_WRONG;
    }
    if (f->priorityLevel == PR_WEATHER && !f->resolved) {
        wrongCommand("weather diversion needs [08] Reroute");
        return CMD_WRONG;
    }
    if (f->status == FS_CLEARED) {
        wrongCommand(callsign + " is already cleared - use [08] Reroute to change runway");
        return CMD_WRONG;
    }

    Route r = router_->findFastestRoute(graph_->findSector(f->currentSector), runway);
    if (!r.found) {
        wrongCommand(callsign + " cannot reach " + graph_->getSectorName(runway) + " from " + f->currentSector);
        return CMD_WRONG;
    }
    bool emergency = f->priorityLevel >= PR_FUEL && f->priorityLevel <= PR_MECHANICAL;
    if (emergency && !graph_->isEmergencyRunway(runway))
        cout << "  Warning: " << graph_->getSectorName(runway) << " is not emergency-capable (landing there costs -"
             << rules_.penWrongRunway << ").\n";
    clearFlightCore(f, runway, "CLEAR");
    router_->printRoute(r);
    history_->logCommand(tick_, "CLEAR", callsign, "to " + graph_->getSectorName(runway));
    return CMD_OK;
}

// [08] Reroute flight
CmdResult GameEngine::cmdReroute() {
    string callsign = toUpper(ask("Callsign: "));
    Flight* f = reg_->findFlight(callsign);
    if (!f) {
        wrongCommand("flight " + callsign + " does not exist");
        return CMD_WRONG;
    }
    string runwayText = ask("Alternate runway: ");
    int runway = resolveRunway(runwayText);
    if (runway < 0) {
        wrongCommand("runway '" + runwayText + "' does not exist");
        return CMD_WRONG;
    }
    if (!f->resolved && f->priorityLevel <= PR_CYBER) {
        wrongCommand(callsign + " has an unresolved " + string(priorityName(f->priorityLevel)) +
                     " event - handle it with [07]/[09]/[11]");
        return CMD_WRONG;
    }
    if (f->assignedRunway == graph_->getSectorName(runway)) {
        wrongCommand(callsign + " is already assigned to " + f->assignedRunway);
        return CMD_WRONG;
    }
    Route r = router_->findFastestRoute(graph_->findSector(f->currentSector), runway);
    if (!r.found) {
        wrongCommand(callsign + " cannot reach " + graph_->getSectorName(runway));
        return CMD_WRONG;
    }

    bool weatherDiversion = (f->priorityLevel == PR_WEATHER && !f->resolved);
    history_->pushSnapshot(f, "REROUTE");
    clearFlightCore(f, runway, nullptr);
    if (weatherDiversion) {
        f->resolved = true;
        f->priorityLevel = PR_NORMAL;
        f->emergencyStartTick = tick_;
        emergenciesResolved_++;
        history_->setTopDeltas(0, 1);
        cout << "  Weather diversion handled.\n";
    } else
        history_->setTopDeltas(0, 0);
    router_->printRoute(r);
    history_->logCommand(tick_, "REROUTE", callsign, "to " + graph_->getSectorName(runway));
    return CMD_OK;
}

// [09] Intercept
CmdResult GameEngine::cmdIntercept() {
    string callsign = toUpper(ask("Callsign: "));
    Flight* f = reg_->findFlight(callsign);
    if (!f) {
        wrongCommand("flight " + callsign + " does not exist");
        return CMD_WRONG;
    }
    if (f->resolved || (f->priorityLevel != PR_WAR && f->priorityLevel != PR_HIJACK)) {
        wrongCommand(callsign + " is not an active war/hijack target");
        return CMD_WRONG;
    }
    bool isWar = (f->priorityLevel == PR_WAR);
    history_->pushSnapshot(f, "INTERCEPT");
    if (isWar)
        cout << "  Bandit " << callsign << " intercepted. Fighters engaged - WAR threat countered.\n";
    else
        cout << "  Intercept team dispatched. HIJACK countered on " << callsign << ".\n";
    settleThreat(f, isWar ? rules_.gainWar : rules_.gainHijack);
    history_->logCommand(tick_, "INTERCEPT", callsign, isWar ? "war" : "hijack");
    return CMD_OK;
}

// [10] Escalate to fuel emergency
CmdResult GameEngine::cmdEscalate() {
    string callsign = toUpper(ask("Callsign: "));
    Flight* f = reg_->findFlight(callsign);
    if (!f) {
        wrongCommand("flight " + callsign + " does not exist");
        return CMD_WRONG;
    }
    if (f->priorityLevel != PR_NORMAL || f->status != FS_HOLDING) {
        wrongCommand("only a waiting NORMAL arrival can be escalated");
        return CMD_WRONG;
    }
    history_->pushSnapshot(f, "ESCALATE");
    dispatch_->removeFlight(f);
    f->priorityLevel = PR_FUEL;
    f->emergencyStartTick = tick_;
    dispatchInsert(f);
    history_->setTopDeltas(0, 0);
    cout << "  " << callsign << " escalated to FUEL priority (window " << rules_.fuelWindow
         << " ticks) and moved to the emergency heap.\n";
    history_->logCommand(tick_, "ESCALATE", callsign, "NORMAL -> FUEL");
    return CMD_OK;
}

// [11] Counter cyber attack
CmdResult GameEngine::cmdCounterCyber() {
    string callsign = toUpper(ask("Callsign under cyber attack: "));
    Flight* f = reg_->findFlight(callsign);
    if (!f) {
        wrongCommand("flight " + callsign + " does not exist");
        return CMD_WRONG;
    }
    if (f->priorityLevel != PR_CYBER || f->resolved) {
        wrongCommand(callsign + " is not under an active cyber attack");
        return CMD_WRONG;
    }
    history_->pushSnapshot(f, "COUNTER_CYBER");
    cout << "  Cyber team engaged. Attack by " << f->threatName << " COUNTERED.\n";
    settleThreat(f, rules_.gainCyber);
    recomputeCyberEffects();
    history_->logCommand(tick_, "COUNTER_CYBER", callsign, "network restored");
    return CMD_OK;
}

// [12] Undo
CmdResult GameEngine::cmdUndo() {
    Snapshot top;
    if (!history_->peekSnapshot(top)) {
        wrongCommand("nothing to undo");
        return CMD_WRONG;
    }
    Flight* f = reg_->findFlight(top.callsign);
    if (f)
        dispatch_->removeFlight(f); // Remove from dispatch before restoring priority.
    Snapshot restored;
    if (!history_->undo(*reg_, restored)) {
        cout << "  " << top.callsign << " is no longer active - the " << top.actionName << " snapshot was discarded.\n";
        history_->logCommand(tick_, "UNDO", top.callsign, "flight gone");
        return CMD_OK;
    }
    f = reg_->findFlight(restored.callsign);
    dispatchInsert(f);
    adjustCred(-restored.credDelta);
    emergenciesResolved_ -= restored.resolvedDelta;
    if (emergenciesResolved_ < 0)
        emergenciesResolved_ = 0;
    recomputeCyberEffects();
    cout << "  UNDO: " << restored.actionName << " on " << restored.callsign << " reverted.\n";
    history_->logCommand(tick_, "UNDO", restored.callsign, "reverted " + restored.actionName);
    return CMD_OK;
}

// [16] Display airspace
void GameEngine::cmdDisplayAirspace() const {
    graph_->displayAdjacencyList();
    graph_->displayAdjacencyMatrix();
    cout << "Network rule check (manual section 4.3.1):\n";
    graph_->validateNetwork(true);
}

// [17] BFS
CmdResult GameEngine::cmdBfs() {
    string text = ask("Source sector (blank = Control Tower): ");
    int source = text.empty() ? graph_->findSector("Control Tower") : resolveSector(text);
    if (source < 0) {
        wrongCommand("sector '" + text + "' does not exist");
        return CMD_WRONG;
    }
    cout << "  BFS radar sweep from " << graph_->getSectorName(source) << ":\n";
    radar_->bfsFrom(source, true);
    cout << "  Sectors within 2 hops of the Control Tower:\n";
    if (radar_->sectorsWithinHops(graph_->findSector("Control Tower"), 2, true) == 0)
        cout << "    (none)\n";
    history_->logCommand(tick_, "BFS", "", graph_->getSectorName(source));
    return CMD_OK;
}

// [18] DFS
CmdResult GameEngine::cmdDfs() {
    string text = ask("Source sector (blank = Alpha Tree): ");
    int source = text.empty() ? graph_->findSector("Alpha Tree") : resolveSector(text);
    if (source < 0) {
        wrongCommand("sector '" + text + "' does not exist");
        return CMD_WRONG;
    }
    cout << "  DFS sector traversal from " << graph_->getSectorName(source) << ":\n";
    radar_->dfsFrom(source);
    int alpha = graph_->findSector("Alpha Tree"), runway17 = graph_->findSector("Runway 17");
    int zone = graph_->findSector("Restricted Zone");
    if (alpha >= 0 && runway17 >= 0)
        cout << "  Runway 17 reachable from Alpha Tree: " << (radar_->isReachableDFS(alpha, runway17) ? "YES" : "NO")
             << "\n";
    for (MissingFlight* m = missingHead_; m != nullptr; m = m->next)
        if (!m->located && zone >= 0)
            cout << "  Path " << m->name << " (" << m->lastKnownSector << ") -> Restricted Zone: "
                 << (radar_->isReachableDFS(graph_->findSector(m->lastKnownSector), zone) ? "YES" : "NO") << "\n";
    history_->logCommand(tick_, "DFS", "", graph_->getSectorName(source));
    return CMD_OK;
}

// [19] Search missing flight
CmdResult GameEngine::cmdMissingSearch() {
    string name = ask("Missing flight name: ");
    MissingFlight* m = findMissing(name);
    if (!m || m->located) {
        wrongCommand("no unresolved missing flight called '" + name + "'");
        return CMD_WRONG;
    }
    if (credibility_ < m->credThreshold) {
        wrongCommand("credibility " + to_string(credibility_) + " is below the " + to_string(m->credThreshold) +
                     " required to search for " + m->name);
        return CMD_WRONG;
    }
    int sector = graph_->findSector(m->lastKnownSector);
    cout << "  BFS search from Control Tower to " << m->lastKnownSector << ":\n";
    if (!radar_->searchMissingFlight(sector)) {
        cout << "  " << m->name
             << " NOT located (no open corridor path). Restore the network and try again before the window closes.\n";
        history_->logCommand(tick_, "SEARCH_MISSING", m->name, "failed");
        return CMD_OK;
    }
    m->located = true;
    int before = credibility_;
    adjustCred(rules_.gainMissing);
    emergenciesResolved_++;
    cout << "  " << m->name << " LOCATED in " << m->lastKnownSector << ". Credibility +" << (credibility_ - before)
         << " -> " << credibility_ << "\n";
    history_->logCommand(tick_, "SEARCH_MISSING", m->name, "located");

    // A missing flight found in the Restricted Zone triggers a hijack event.
    if (graph_->getSectorKind(sector) == SK_RESTRICTED && reg_->findFlight(toUpper(m->name)) == nullptr) {
        cout << "  *** HIJACK-STYLE ALARM *** " << m->name
             << " is inside the Restricted Zone! Intercept with [09] within " << rules_.hijackWindow << " ticks.\n";
        Flight* f = new Flight();
        f->callsign = toUpper(m->name);
        f->aircraftType = "Unknown";
        f->airline = "Unknown";
        f->origin = "Unknown";
        f->destination = "Unknown";
        f->fuelRemaining = 20;
        f->currentSector = m->lastKnownSector;
        f->priorityLevel = PR_HIJACK;
        f->arrivalTick = tick_;
        f->emergencyStartTick = tick_;
        f->threatName = "Unknown (hijack-style alarm)";
        Route nearest = router_->findNearestRunway(sector, true);
        if (nearest.found)
            f->assignedRunway = graph_->getSectorName(nearest.path[nearest.length - 1]);
        assignPilot(f);
        registerFlight(f);
    }
    return CMD_OK;
}

// [20] Dijkstra
CmdResult GameEngine::cmdFastestRoute() {
    string text = ask("Source sector or callsign: ");
    Flight* f = reg_->findFlight(toUpper(text));
    int source = f ? graph_->findSector(f->currentSector) : resolveSector(text);
    if (source < 0) {
        wrongCommand("'" + text + "' is neither a sector nor an active callsign");
        return CMD_WRONG;
    }

    string runwayText = ask("Destination runway (blank = nearest emergency runway): ");
    Route r;
    if (runwayText.empty())
        r = router_->findNearestRunway(source, true);
    else {
        int runway = resolveRunway(runwayText);
        if (runway < 0) {
            wrongCommand("runway '" + runwayText + "' does not exist");
            return CMD_WRONG;
        }
        r = router_->findFastestRoute(source, runway);
    }
    cout << "  Fastest route from " << graph_->getSectorName(source) << ":\n";
    router_->printRoute(r);
    router_->printDijkstraTable(source);
    history_->logCommand(tick_, "DIJKSTRA", f ? f->callsign : string(""), graph_->getSectorName(source));
    return CMD_OK;
}

// [21] Kruskal MST
CmdResult GameEngine::cmdMst() {
    bool connected = mst_->computeMST();
    cout << "  Minimum radar coverage (Kruskal):\n";
    mst_->displayMST();
    if (connected) {
        cout << "  Minimality check:\n";
        mst_->verifyConnectivity();
    }
    history_->logCommand(tick_, "MST", "", "cost " + to_string(mst_->getTotalCost()));
    return CMD_OK;
}

// [22] Compare BST and AVL
void GameEngine::cmdCompareTrees() const {
    cout << "Live indexes: " << bst_->size() << " flights | BST height " << bst_->height() << " | AVL height "
         << avl_->height() << "\n";
    avl_->displayRotationStats();
    cout << "\nDemo with 15 alphabetical callsigns:\n";
    runHeightComparisonDemo(pathFor("avl_demo.txt"));
}

// Module 11 - File Persistence (Leaderboard)

static void warnLine(const string& file, int lineNo, const char* why) {
    cout << "  [warning] " << file << " line " << lineNo << " skipped: " << why << "\n";
}

int LeaderBoard::countDataLines(const string& filename) {
    ifstream in(filename.c_str());
    if (!in.good())
        return -1;
    int count = 0;
    string line;
    while (readLine(in, line)) {
        line = trim(line);
        if (!line.empty() && line[0] != '#')
            count++;
    }
    return count;
}

// flights.txt
int LeaderBoard::loadFlights(const string& filename, Flight**& outFlights) {
    outFlights = nullptr;
    int capacity = countDataLines(filename);
    if (capacity < 0) {
        cout << "  [warning] cannot open " << filename << " - starting with no initial flights.\n";
        return -1;
    }
    outFlights = new Flight*[capacity > 0 ? capacity : 1];
    ifstream in(filename.c_str());
    string line, f[11];
    int count = 0, lineNo = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#')
            continue;
        if (splitLine(line, '|', f, 11) != 11) {
            warnLine(filename, lineNo, "expected 11 fields");
            continue;
        }
        int pax, fuel, priority, arrival;
        if (!toInt(f[5], pax) || !toInt(f[6], fuel) || !toInt(f[9], priority) || !toInt(f[10], arrival) || pax < 0 ||
            fuel < 1 || priority < 1 || priority > 9 || arrival < 0) {
            warnLine(filename, lineNo, "bad number");
            continue;
        }
        if (f[0].empty()) {
            warnLine(filename, lineNo, "empty callsign");
            continue;
        }
        Flight* fl = new Flight();
        fl->callsign = toUpper(f[0]);
        fl->aircraftType = f[1];
        fl->airline = f[2];
        fl->origin = f[3];
        fl->destination = f[4];
        fl->passengerCount = pax;
        fl->fuelRemaining = fuel;
        fl->currentSector = f[7];
        fl->assignedRunway = f[8];
        fl->priorityLevel = priority;
        fl->arrivalTick = arrival;
        outFlights[count++] = fl;
    }
    return count;
}

// crew.txt
int LeaderBoard::loadCrew(const string& filename, Registration& reg) {
    ifstream in(filename.c_str());
    if (!in.good()) {
        cout << "  [warning] cannot open " << filename << " - no crew loaded.\n";
        return -1;
    }
    string line, f[4];
    int count = 0, lineNo = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#')
            continue;
        if (splitLine(line, '|', f, 4) != 4 || f[0].empty() || f[1].empty()) {
            warnLine(filename, lineNo, "expected 4 fields");
            continue;
        }
        if (reg.crewIdExists(f[0])) {
            warnLine(filename, lineNo, "duplicate employee id");
            continue;
        }
        reg.addCrew(f[0], f[1], f[2], f[3]);
        count++;
    }
    return count;
}

// airspace.txt
bool LeaderBoard::loadAirspace(const string& filename, SpaceGraph& graph) {
    ifstream in(filename.c_str());
    if (!in.good()) {
        cout << "  [warning] cannot open " << filename << ".\n";
        return false;
    }
    string line, f[4];
    int lineNo = 0, vertices = 0, edges = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#')
            continue;
        int parts = splitLine(line, '|', f, 4);
        if (f[0] == "V" && parts >= 3) { // V|name|kind
            int kind = -1;
            if (f[2] == "SECTOR")
                kind = SK_SECTOR;
            else if (f[2] == "RUNWAY")
                kind = SK_RUNWAY;
            else if (f[2] == "EMERGENCY_RUNWAY")
                kind = SK_EMERGENCY_RUNWAY;
            else if (f[2] == "RESTRICTED")
                kind = SK_RESTRICTED;
            if (kind == -1 || graph.addSector(f[1], kind) == -1) {
                warnLine(filename, lineNo, "bad vertex");
                continue;
            }
            vertices++;
        } else if (f[0] == "E" && parts == 4) { // E|from|to|ticks
            int weight;
            if (!toInt(f[3], weight) || weight <= 0 || !graph.addCorridor(f[1], f[2], weight)) {
                warnLine(filename, lineNo, "bad corridor");
                continue;
            }
            edges++;
        } else
            warnLine(filename, lineNo, "unknown record");
    }
    return vertices > 0 && edges > 0;
}

// scenario.txt
int LeaderBoard::loadScenario(const string& filename, ScenarioEvent*& outEvents) {
    outEvents = nullptr;
    int capacity = countDataLines(filename);
    if (capacity < 0) {
        cout << "  [warning] cannot open " << filename << " - no scheduled events.\n";
        return -1;
    }
    outEvents = new ScenarioEvent[capacity > 0 ? capacity : 1];
    ifstream in(filename.c_str());
    string line, f[11];
    int count = 0, lineNo = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#')
            continue;
        int parts = splitLine(line, '|', f, 11);
        ScenarioEvent& e = outEvents[count];
        if (f[0] == "E" && parts == 11) {
            int tick, pax, fuel;
            if (!toInt(f[1], tick) || !toInt(f[6], pax) || !toInt(f[7], fuel) || tick < 1 || fuel < 1) {
                warnLine(filename, lineNo, "bad number");
                continue;
            }
            e.tick = tick;
            e.type = toUpper(f[2]);
            e.callsign = toUpper(f[3]);
            e.aircraftType = f[4];
            e.airline = f[5];
            e.passengers = pax;
            e.fuel = fuel;
            e.sector = f[8];
            e.runway = f[9];
            e.threat = f[10];
            bool knownType = e.type == "NORMAL" || e.type == "FUEL" || e.type == "MEDICAL" || e.type == "WEATHER" ||
                             e.type == "MECHANICAL" || e.type == "HIJACK" || e.type == "CYBER" || e.type == "WAR";
            if (!knownType) {
                warnLine(filename, lineNo, "unknown event type");
                continue;
            }
            count++;
        } else if (f[0] == "M" && parts == 6) {
            int tick, window, threshold;
            if (!toInt(f[1], tick) || !toInt(f[4], window) || !toInt(f[5], threshold) || tick < 1 || window < 1) {
                warnLine(filename, lineNo, "bad number");
                continue;
            }
            e.tick = tick;
            e.type = "MISSING";
            e.callsign = toUpper(f[2]);
            e.sector = f[3];
            e.fuel = window;
            e.passengers = threshold; // Missing events reuse fuel and passenger fields.
            count++;
        } else
            warnLine(filename, lineNo, "unknown record");
    }
    return count;
}

// rules.txt

static bool applyRule(Rules& r, const string& key, int value) {
    struct Item {
        const char* name;
        int* target;
        int low;
        int high;
    };
    Item items[] = {{"MAX_TICKS", &r.maxTicks, 1, 500},
                    {"START_CRED", &r.startCred, 1, 200},
                    {"MAX_CRED", &r.maxCred, 1, 1000},
                    {"ACTIONS_PER_TURN", &r.actionsPerTurn, 1, 5},
                    {"WAR_WINDOW", &r.warWindow, 1, 30},
                    {"HIJACK_WINDOW", &r.hijackWindow, 1, 30},
                    {"CYBER_CORRIDOR_TICKS", &r.cyberCorridorTicks, 1, 30},
                    {"CYBER_TOWER_TICKS", &r.cyberTowerTicks, 1, 30},
                    {"FUEL_WINDOW", &r.fuelWindow, 1, 30},
                    {"MEDICAL_WINDOW", &r.medicalWindow, 1, 30},
                    {"WEATHER_WINDOW", &r.weatherWindow, 1, 30},
                    {"MECHANICAL_WINDOW", &r.mechanicalWindow, 1, 30},
                    {"NORMAL_WINDOW", &r.normalWindow, 1, 60},
                    {"GAIN_LANDING", &r.gainLanding, 0, 100},
                    {"GAIN_HIJACK", &r.gainHijack, 0, 100},
                    {"GAIN_CYBER", &r.gainCyber, 0, 100},
                    {"GAIN_WAR", &r.gainWar, 0, 100},
                    {"GAIN_MISSING", &r.gainMissing, 0, 100},
                    {"PEN_WRONG", &r.penWrong, 0, 100},
                    {"PEN_FAIL_HIJACK", &r.penFailHijack, 0, 200},
                    {"PEN_FAIL_CYBER", &r.penFailCyber, 0, 200},
                    {"PEN_CRASH", &r.penCrash, 0, 200},
                    {"PEN_WRONG_RUNWAY", &r.penWrongRunway, 0, 100},
                    {"PEN_MEDICAL", &r.penMedical, 0, 200},
                    {"PEN_TOWER_EXTRA", &r.penTowerExtra, 0, 100},
                    {"CYBER_TOWER_FATAL", &r.cyberTowerFatal, 0, 1}};
    for (unsigned i = 0; i < sizeof(items) / sizeof(items[0]); i++)
        if (key == items[i].name) {
            if (value < items[i].low || value > items[i].high)
                return false;
            *items[i].target = value;
            return true;
        }
    return false;
}

bool LeaderBoard::loadRules(const string& filename, Rules& rules) {
    ifstream in(filename.c_str());
    if (!in.good()) {
        cout << "  [warning] cannot open " << filename << " - using default rules.\n";
        return false;
    }
    Rules fresh;
    fresh.winCount = 0;
    fresh.loseCount = 0;
    string line;
    int lineNo = 0, goodLines = 0;
    while (readLine(in, line)) {
        lineNo++;
        line = trim(line);
        if (line.empty() || line[0] == '#')
            continue;
        size_t equals = line.find('=');
        if (equals == string::npos || equals == 0) {
            warnLine(filename, lineNo, "expected KEY=VALUE");
            continue;
        }
        string key = toUpper(trim(line.substr(0, equals)));
        string value = trim(line.substr(equals + 1));
        if (key == "WIN") {
            if (fresh.winCount < 4) {
                fresh.winText[fresh.winCount++] = value;
                goodLines++;
            }
            continue;
        }
        if (key == "LOSE") {
            if (fresh.loseCount < 8) {
                fresh.loseText[fresh.loseCount++] = value;
                goodLines++;
            }
            continue;
        }
        int number;
        if (!toInt(value, number) || !applyRule(fresh, key, number)) {
            warnLine(filename, lineNo, "unknown key or invalid value");
            continue;
        }
        goodLines++;
    }
    if (goodLines == 0) {
        cout << "  [warning] " << filename << " is empty/corrupt - using default rules.\n";
        return false;
    }

    Rules defaults; // Keep default win/lose text if none was loaded.
    if (fresh.winCount == 0) {
        fresh.winCount = defaults.winCount;
        for (int i = 0; i < defaults.winCount; i++)
            fresh.winText[i] = defaults.winText[i];
    }
    if (fresh.loseCount == 0) {
        fresh.loseCount = defaults.loseCount;
        for (int i = 0; i < defaults.loseCount; i++)
            fresh.loseText[i] = defaults.loseText[i];
    }
    if (fresh.startCred > fresh.maxCred)
        fresh.startCred = fresh.maxCred;
    rules = fresh;
    return true;
}

int LeaderBoard::loadTextLines(const string& filename, string*& lines) {
    lines = nullptr;
    ifstream in(filename.c_str());
    if (!in.good())
        return -1;
    int count = 0;
    string line;
    while (readLine(in, line))
        count++;
    lines = new string[count > 0 ? count : 1];
    ifstream again(filename.c_str());
    int i = 0;
    while (i < count && readLine(again, line))
        lines[i++] = line;
    return count;
}

// leaderboard.txt

int LeaderBoard::loadEntries(LeaderEntry*& out) const {
    out = nullptr;
    ifstream in(leaderboardFile_.c_str());
    if (!in.good())
        return 0;
    int capacity = 0;
    string line;
    while (readLine(in, line))
        capacity++;
    if (capacity == 0)
        return 0;
    out = new LeaderEntry[capacity];
    ifstream again(leaderboardFile_.c_str());
    string f[9];
    int count = 0;
    while (readLine(again, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#')
            continue;
        if (splitLine(line, '|', f, 9) != 9)
            continue;
        LeaderEntry e;
        if (!toInt(f[0], e.seq) || !toInt(f[3], e.cred) || !toInt(f[4], e.ticks) || !toInt(f[5], e.crashes) ||
            !toInt(f[6], e.hijacks) || !toInt(f[7], e.breaches))
            continue;
        if (f[2] != "WIN" && f[2] != "LOSE")
            continue;
        e.cro = f[1];
        e.result = f[2];
        e.date = f[8];
        out[count++] = e;
    }
    return count;
}

// Rank by win, credibility, ticks, date, then sequence.
bool LeaderBoard::ranksBefore(const LeaderEntry& a, const LeaderEntry& b) {
    bool aWon = (a.result == "WIN"), bWon = (b.result == "WIN");
    if (aWon != bWon)
        return aWon;
    if (a.cred != b.cred)
        return a.cred > b.cred;
    if (a.ticks != b.ticks)
        return a.ticks > b.ticks;
    if (a.date != b.date)
        return a.date > b.date;
    return a.seq > b.seq;
}

// Append results without overwriting old games.
bool LeaderBoard::saveResult(const string& commander, const string& result, int credibility, int ticks, int crashes,
                             int hijacks, int breaches) {
    LeaderEntry* old = nullptr;
    int number = loadEntries(old) + 1;
    delete[] old;
    ofstream out(leaderboardFile_.c_str(), ios::app);
    if (!out.good()) {
        cout << "  [warning] cannot write " << leaderboardFile_ << ".\n";
        return false;
    }
    out << number << "|" << commander << "|" << result << "|" << credibility << "|" << ticks << "|" << crashes << "|"
        << hijacks << "|" << breaches << "|" << currentDateTime() << "\n";
    return true;
}

void LeaderBoard::displayLeaderboard() const {
    LeaderEntry* entries = nullptr;
    int n = loadEntries(entries);
    cout << "============================ LEADERBOARD ============================\n";
    if (n == 0) {
        cout << "  No games recorded yet. Play a game first!\n";
        delete[] entries;
        return;
    }

    for (int i = 1; i < n; i++) { // Insertion sort by rank.
        LeaderEntry current = entries[i];
        int j = i - 1;
        while (j >= 0 && ranksBefore(current, entries[j])) {
            entries[j + 1] = entries[j];
            j--;
        }
        entries[j + 1] = current;
    }
    cout << padRight("Rank", 6) << padRight("CRO", 18) << padRight("Result", 7) << padRight("Cred", 6)
         << padRight("Ticks", 6) << padRight("Crash", 6) << padRight("Hijack", 7) << padRight("Breach", 7) << "Date\n";
    for (int i = 0; i < n; i++)
        cout << padRight(to_string(i + 1), 6) << padRight(entries[i].cro, 18) << padRight(entries[i].result, 7)
             << padRight(to_string(entries[i].cred), 6) << padRight(to_string(entries[i].ticks), 6)
             << padRight(to_string(entries[i].crashes), 6) << padRight(to_string(entries[i].hijacks), 7)
             << padRight(to_string(entries[i].breaches), 7) << entries[i].date << "\n";
    delete[] entries;
}
