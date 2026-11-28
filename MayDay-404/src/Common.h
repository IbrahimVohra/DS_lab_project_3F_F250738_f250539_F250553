#pragma once
#include <iostream>
#include <fstream>
#include <string>
#include <cstring>
#include <cstdlib>
#include <ctime>
using namespace std;

//Constants for the simulation.
const int MAX_SECTORS   = 24;   // the airspace graph never holds more vertices than this
const int MAX_ROUTE_LEN = 24;   // a route can't be longer than the number of vertices

// Emergency priority: 1 is the most urgent, 9 is a routine landing (Table 7 of the manual)
enum Priority {
    PR_WAR = 1, 
    PR_HIJACK = 2, 
    PR_CYBER = 3, 
    PR_MISSING = 4, 
    PR_FUEL = 5,
    PR_MEDICAL = 6, 
    PR_WEATHER = 7, 
    PR_MECHANICAL = 8, 
    PR_NORMAL = 9
};

// A flight is either waiting for clearance or already flying to its runway
enum FlightStatus { 
    FS_HOLDING = 0, 
    FS_CLEARED = 1 };

// What kind of place a graph vertex is
enum SectorKind { 
    SK_SECTOR = 0, 
    SK_RUNWAY = 1, 
    SK_EMERGENCY_RUNWAY = 2, 
    SK_RESTRICTED = 3 };

inline const char* priorityName(int p) {
    static const char* names[] = { "INVALID", "WAR", "HIJACK", "CYBER", "MISSING",
                                   "FUEL", "MEDICAL", "WEATHER", "MECHANICAL", "NORMAL" };
    return (p >= 1 && p <= 9) ? names[p] : names[0];
}


// Cuts spaces, tabs and line endings from both ends
inline string trim(const string& s) {
    int start = 0, end = (int)s.size() - 1;
    while (start <= end && (s[start] == ' ' || s[start] == '\t' || s[start] == '\r' || s[start] == '\n')) start++;
    while (end >= start && (s[end] == ' ' || s[end] == '\t' || s[end] == '\r' || s[end] == '\n')) end--;
    return s.substr(start, end - start + 1);
}

inline string toUpper(string s) {
    for (size_t i = 0; i < s.size(); i++)
        if (s[i] >= 'a' && s[i] <= 'z') s[i] = (char)(s[i] - 32);
    return s;
}

inline string toLower(string s) {
    for (size_t i = 0; i < s.size(); i++)
        if (s[i] >= 'A' && s[i] <= 'Z') s[i] = (char)(s[i] + 32);
    return s;
}

inline bool equalsIgnoreCase(const string& a, const string& b) { return toLower(a) == toLower(b); }

inline string replaceChar(string s, char from, char to) {
    for (size_t i = 0; i < s.size(); i++)
        if (s[i] == from) s[i] = to;
    return s;
}

// Turns text into a number. Returns false (instead of crashing) if it isn't a clean integer.
inline bool toInt(const string& s, int& out) {
    size_t i = 0;
    bool negative = false;
    if (s.empty()) return false;
    if (s[0] == '-' || s[0] == '+') { negative = (s[0] == '-'); i = 1; }
    if (i >= s.size() || s.size() - i > 9) return false;        // nothing after the sign, or too long
    long long value = 0;
    for (; i < s.size(); i++) {
        if (s[i] < '0' || s[i] > '9') return false;
        value = value * 10 + (s[i] - '0');
    }
    out = (int)(negative ? -value : value);
    return true;
}

// Splits "a|b|c" into parts[]. Each part is trimmed. Returns how many parts were found.
inline int splitLine(const string& line, char delimiter, string parts[], int maxParts) {
    int count = 0;
    string current;
    for (size_t i = 0; i < line.size(); i++) {
        if (line[i] == delimiter && count < maxParts - 1) { parts[count++] = trim(current); current = ""; }
        else current += line[i];
    }
    if (count < maxParts) parts[count++] = trim(current);
    return count;
}

inline string padRight(string s, int width) { while ((int)s.size() < width) s += ' '; return s; }
inline string padLeft(string s, int width)  { while ((int)s.size() < width) s = " " + s; return s; }
inline string twoDigits(int v) { return (v < 10 ? "0" : "") + to_string(v); }

inline string currentDateTime() {                   
    time_t now = time(nullptr);
    tm* t = localtime(&now);
    if (!t) return "0000-00-00 00:00";
    return to_string(t->tm_year + 1900) + "-" + twoDigits(t->tm_mon + 1) + "-" + twoDigits(t->tm_mday) +
           " " + twoDigits(t->tm_hour) + ":" + twoDigits(t->tm_min);
}

inline bool fileExists(const string& path) { ifstream f(path.c_str()); return f.good(); }

// Reads one line from a file, dropping a Windows '\r' if there is one. False at end of file.
inline bool readLine(istream& in, string& out) {
    if (!getline(in, out)) return false;
    if (!out.empty() && out[out.size() - 1] == '\r') out.erase(out.size() - 1);
    return true;
}


inline unsigned long long& randomState() { static unsigned long long state = 88172645463325252ULL; return state; }

inline void seedRandom(unsigned long long seed) { randomState() = seed ? seed : 1ULL; }

inline int randomInt(int low, int high) {            // both ends included
    if (high <= low) return low;

    randomState() = randomState() * 6364136223846793005ULL + 1442695040888963407ULL;
    unsigned long long r = randomState() >> 33;

    return low + (int)(r % (unsigned long long)(high - low + 1));
}

inline bool& inputClosed() { static bool closed = false; return closed; }   // true once stdin hits end-of-file

inline bool readInputLine(const string& prompt, string& out) {
    cout << prompt;
    cout.flush();
    if (!getline(cin, out)) { inputClosed() = true; out = ""; return false; }
    out = trim(out);
    return true;
}

inline string ask(const string& prompt) { string s; readInputLine(prompt, s); return s; }

inline int readInputInt(const string& prompt, int& out) {
    string line;
    if (!readInputLine(prompt, line)) return -1;
    return toInt(line, out) ? 1 : 0;
}

// This is also the node of linked list
struct Flight {
    string callsign, aircraftType, airline, origin, destination;
    int    passengerCount = 0;
    int    fuelRemaining = 0;           // counted in ticks
    string currentSector, assignedRunway;
    int    arrivalTick = 0;
    int    priorityLevel = PR_NORMAL;

    // extra fields the simulation needs
    string pilotName, threatName;
    int    status = FS_HOLDING;
    int    emergencyStartTick = 0;      // when this flight's emergency clock started ticking
    int    cyberStage = 0;              // 0 nothing, 1 corridor disabled, 2 tower degraded
    int    corridorA = -1, corridorB = -1;     // the corridor a cyber attack targets
    int    route[MAX_ROUTE_LEN];        // sector numbers of the planned route (a plain array)
    int    routeLen = 0, routeIdx = 0;  // route length and where on the route we are
    int    hopTicksLeft = 0;            // ticks left until the current corridor is finished
    bool   resolved = false;            // hijack intercepted, cyber countered, weather rerouted...

    Flight* next = nullptr;             // next flight in the registry list
    Flight() { 
        for (int i = 0; i < MAX_ROUTE_LEN; i++) route[i] = -1;
    }
};

struct CrewRecord {
    string employeeID, 
           name, 
           role,
           assignedCallsign;
    CrewRecord* next = nullptr;
};

// A flight that vanished from radar. Kept in its own list, not in the registry.
struct MissingFlight {
    string name, lastKnownSector;
    int  tickWindow = 0, credThreshold = 0, spawnTick = 0;
    bool located = false;
    MissingFlight* next = nullptr;
};

// One line of scenario.txt
struct ScenarioEvent {
    int    tick = 0;
    string type;                        
    string callsign, aircraftType, airline;
    int    passengers = 0, fuel = 0;
    string sector, runway, threat;      // * means pick one at random
    bool   done = false;
};

// Numbers from rules.txt. The defaults below are used if the file is missing or broken.
struct Rules {
    int maxTicks = 30, startCred = 100, maxCred = 200, actionsPerTurn = 2;
    int warWindow = 2, hijackWindow = 3, cyberCorridorTicks = 2, cyberTowerTicks = 3;
    int fuelWindow = 5, medicalWindow = 4, weatherWindow = 4, mechanicalWindow = 5, normalWindow = 8;
    int gainLanding = 2, gainHijack = 20, gainCyber = 15, gainWar = 30, gainMissing = 20;
    int penWrong = 5, penFailHijack = 20, penFailCyber = 15, penCrash = 50;
    int penWrongRunway = 10, penMedical = 25, penTowerExtra = 5;
    int cyberTowerFatal = 0;            // 1 = a degraded tower ends the game
    string winText[4];  int winCount = 1;
    string loseText[8]; int loseCount = 4;
    Rules() {
        winText[0]  = "Survive all ticks with no crash, hijack, breach or war failure.";
        loseText[0] = "Any crash, successful hijack or restricted-airspace breach.";
        loseText[1] = "War aircraft not cleared or intercepted in time.";
        loseText[2] = "Credibility reaches zero.";
        loseText[3] = "You exit to the main menu mid-game (counts as a loss).";
    }
};

// Prints the flight table (used by the menu options that list flights)
inline void printFlightHeader() {
    cout << padRight("CALLSIGN", 9) 
        << padRight("TYPE", 17) 
        << padRight("SECTOR", 22)
         << padRight("RUNWAY", 11) 
        << padRight("PRIORITY", 12)
        << padRight("FUEL", 5) 
        << "STATUS\n";
}

inline void printFlightLine(const Flight* f) {
    cout << padRight(f->callsign, 9) 
        << padRight(f->aircraftType, 17) 
        << padRight(f->currentSector, 22)
         << padRight(f->assignedRunway, 11) 
        << padRight(priorityName(f->priorityLevel), 12)
        << padRight(to_string(f->fuelRemaining), 5) 
        << (f->status == FS_CLEARED ? "CLEARED" : "HOLDING") << "\n";
}
