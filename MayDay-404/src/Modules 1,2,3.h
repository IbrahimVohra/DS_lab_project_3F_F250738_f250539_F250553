#pragma once
#include "Common.h"

// Module 1:

// Hash table that finds a flight by callsign almost instantly.
class HashTable {
private:
    struct Slot {
        string  key;
        Flight* flight = nullptr;
        int     state = 0;                  // 0 = empty, 1 = used, 2 = deleted 
    };
    Slot* hashSlots;
    int   tableSize;                            // always a prime number
    int   elementCount = 0;
    int   tombstoneCount = 0;
    int  collisionCount = 0;                  // inserts that did not land in their first slot
    int   longestProbeLength = 0;

    int  hashFunction(const string& key) const;
    static bool isPrime(int n);
    static int  nextPrime(int n);
    HashTable(const HashTable&) = delete;   // owns memory, so no copying
    HashTable& operator=(const HashTable&) = delete;
public:
    HashTable(int size = 101);
    ~HashTable();
    bool    insert(const string& key, Flight* flight);   // false if the key already exists
    Flight* find(const string& key) const;               // nullptr if not found
    bool remove(const string& key);
    int  probesFor(const string& key) const;          // how many slots a lookup looks at
    void displayStats() const;
    int getCount() const { return elementCount; }
    int getSize() const { return tableSize; }
    double loadFactor() const { return (double)elementCount / tableSize; }
};

// The registry: a singly linked list of flights plus a list of crew.
class Registration {
private:
    Flight* headPointer = nullptr;
    Flight* tailPointer = nullptr;
    CrewRecord* crewHead = nullptr;
    CrewRecord* crewTail = nullptr;

    int flightCount = 0;
    int crewCount = 0;
    HashTable hashTable;
    Registration(const Registration&) = delete;
    Registration& operator=(const Registration&) = delete;
public:
    Registration() : hashTable(101) {}
    ~Registration();

    bool addFlight(Flight* f);                        // adds at the tail and in the hash table
    bool removeFlight(const string& callsign);
    Flight* findFlight(const string& callsign) const;
    Flight* findFlightLinear(const string& callsign) const;
    void updateAllFlights();                          // one tick passes: every flight burns 1 fuel
    void displayAllFlights() const;
    int getFlightCount() const { return flightCount; }
    Flight* head() const { return headPointer; }               // lets other code walk the list
    void displayHashStats() const { hashTable.displayStats(); }
    int  lookupProbes(const string& callsign) const { return hashTable.probesFor(callsign); }

    void addCrew(const string& id, const string& name, const string& role, const string& callsign);
    void displayAllCrew() const;
    int getCrewCount() const { return crewCount; }
    bool getPilotFor(const string& callsign, string& nameOut) const;
    bool getCrewNameAt(int index, string& nameOut, bool pilotsOnly) const;
    int  countPilots() const;
    bool crewIdExists(const string& id) const;
};


// First come, first served line for routine arrivals 
class FlightQueue {
private:
    struct QNode { Flight* flight; QNode* next; };
    QNode* queueFront = nullptr;
    QNode* queueRear = nullptr;
    int elementCount = 0;
    FlightQueue(const FlightQueue&) = delete;
    FlightQueue& operator=(const FlightQueue&) = delete;
public:
    FlightQueue() {}
    ~FlightQueue();
    void enqueue(Flight* f);
    Flight* dequeue();
    Flight* front() const { return queueFront ? queueFront->flight : nullptr; }
    bool isEmpty() const { return elementCount == 0; }
    int  size() const { return elementCount; }
    bool removeFlight(Flight* f);        // takes a flight out from the middle of the line
    void display() const;
};

// Min-heap for emergencies.
class FlightMinHeap {
private:
    Flight** storageData;
    int arrayCapacity = 16;
    int elementCount = 0;
    static bool moreUrgent(const Flight* a, const Flight* b);
    void siftUp(int i);
    void siftDown(int i);
    void grow();
    FlightMinHeap(const FlightMinHeap&) = delete;
    FlightMinHeap& operator=(const FlightMinHeap&) = delete;
public:
    FlightMinHeap() { storageData = new Flight * [arrayCapacity]; }
    ~FlightMinHeap() { delete[] storageData; }
    void insert(Flight* f);
    Flight* extractMin();
    Flight* peekMin() const { return elementCount ? storageData[0] : nullptr; }
    bool isEmpty() const { return elementCount == 0; }
    int size() const { return elementCount; }
    bool removeFlight(Flight* f);
    void display() const;
};

// Ties the queue and the heap together
class EmergencyLanding {
private:
    FlightQueue normalFlightQueue;
    FlightMinHeap emergencyFlightHeap;
public:
    // the operations the manual asks for
    void enqueueNormal(Flight* f) { normalFlightQueue.enqueue(f); }
    bool isEmptyNormal() const { return normalFlightQueue.isEmpty(); }
    void displayNormalQueue() const { normalFlightQueue.display(); }
    void insertEmergency(Flight* f) { emergencyFlightHeap.insert(f); }
    bool isEmptyHeap() const { return emergencyFlightHeap.isEmpty(); }
    void displayHeap() const { emergencyFlightHeap.display(); }

    Flight* dequeueNormal() { return normalFlightQueue.dequeue(); }
    Flight* frontNormal() const { return normalFlightQueue.front(); }
    Flight* extractMin() { return emergencyFlightHeap.extractMin(); }
    Flight* peekMin() const { return emergencyFlightHeap.peekMin(); }

    // extras 
    Flight* nextLanding();                  // normal queue first, otherwise the heap
    Flight* peekNextLanding() const;
    void insertByPriority(Flight* f);    // priority 9 -> queue, everything else -> heap
    void removeFlight(Flight* f);
    int emergencyCount() const { return emergencyFlightHeap.size(); }
    void displayPending() const;
};

struct Snapshot {
    string callsign, actionName, runway, sector;
    int    priority = PR_NORMAL, status = FS_HOLDING;
    bool   resolved = false;
    int    emergencyStartTick = 0;
    int    route[MAX_ROUTE_LEN];
    int    routeLen = 0, routeIdx = 0, hopTicksLeft = 0;
    int    credDelta = 0;                   // credibility the command gave (so undo can take it back)
    int    resolvedDelta = 0;
    Snapshot* next = nullptr;
    Snapshot() { for (int i = 0; i < MAX_ROUTE_LEN; i++) route[i] = -1; }
};

// One line of the command log 
struct CommandNode {
    int    id, tick;
    string action, callsign, detail;
    CommandNode* prev;
    CommandNode* next;
};

class CommandHistory {
private:
    CommandNode* headPointer = nullptr;
    CommandNode* tailPointer = nullptr;
    int elementCount = 0, nextIdentifier = 1;
    Snapshot* stackTop = nullptr;
    int undoStackSize = 0;
    CommandHistory(const CommandHistory&) = delete;
    CommandHistory& operator=(const CommandHistory&) = delete;
public:
    CommandHistory() {}
    ~CommandHistory();
    void logCommand(int tick, const string& action, const string& callsign, const string& detail = "");
    void pushSnapshot(const Flight* f, const string& action);   // call this BEFORE changing the flight
    void setTopDeltas(int credDelta, int resolvedDelta);
    bool peekSnapshot(Snapshot& out) const;
    bool undo(Registration& reg, Snapshot& restored);           // false if nothing to undo
    void displayHistory(int count) const;
    void displayLastCommand() const;
    int  getCommandCount() const { return elementCount; }
    int  getUndoDepth() const { return undoStackSize; }
};
