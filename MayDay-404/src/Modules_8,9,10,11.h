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