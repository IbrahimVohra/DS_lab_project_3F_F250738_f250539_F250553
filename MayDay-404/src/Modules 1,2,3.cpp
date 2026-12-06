#include "Student1.h"

// HashTable

bool HashTable::isPrime(int n) {
    if (n < 2) return false;
    for (int i = 2; i * i <= n; i++)
        if (n % i == 0) return false;
    return true;
}

int HashTable::nextPrime(int n) {
    while (!isPrime(n)) n++;
    return n;
}

HashTable::HashTable(int size) {
    tableSize = nextPrime(size < 11 ? 11 : size);     // the size must be prime
    hashSlots = new Slot[tableSize];
}

HashTable::~HashTable() { delete[] hashSlots; }      // the flights belong to Registration, not to us

int HashTable::hashFunction(const string& key) const {
    int hashValue = 0;
    for (size_t i = 0; i < key.size(); i++)
        hashValue = (hashValue * 31 + (unsigned char)key[i]) % tableSize;
    return hashValue;
}

bool HashTable::insert(const string& key, Flight* flight) {
    if (key.empty() || flight == nullptr) return false;
    if (find(key) != nullptr) return false;       // callsigns must be unique

    int start = hashFunction(key);
    int firstTombstone = -1;                      // a deleted slot we can reuse
    int target = -1;
    int probes = 0;
    for (; probes < tableSize; probes++) {            // walk forward until we hit an empty slot
        int i = (start + probes) % tableSize;
        if (hashSlots[i].state == 0) { target = (firstTombstone != -1) ? firstTombstone : i; break; }
        if (hashSlots[i].state == 2 && firstTombstone == -1) firstTombstone = i;
    }
    if (target == -1) target = firstTombstone;    // no empty slot, maybe a deleted one
    if (target == -1) return false;

    if (hashSlots[target].state == 2) tombstoneCount--;
    hashSlots[target].key = key;
    hashSlots[target].flight = flight;
    hashSlots[target].state = 1;
    elementCount++;
    if (probes > 0) collisionCount++;
    if (probes + 1 > longestProbeLength) longestProbeLength = probes + 1;
    return true;
}

Flight* HashTable::find(const string& key) const {
    int start = hashFunction(key);
    for (int probes = 0; probes < tableSize; probes++) {
        int i = (start + probes) % tableSize;

        // empty slot: the key can't be further on
        if (hashSlots[i].state == 0) return nullptr;
        if (hashSlots[i].state == 1 && hashSlots[i].key == key) return hashSlots[i].flight;
    }
    return nullptr;
}

int HashTable::probesFor(const string& key) const {
    int start = hashFunction(key);
    for (int probes = 0; probes < tableSize; probes++) {
        int i = (start + probes) % tableSize;
        if (hashSlots[i].state == 0) return probes + 1;
        if (hashSlots[i].state == 1 && hashSlots[i].key == key) return probes + 1;
    }
    return tableSize;
}

bool HashTable::remove(const string& key) {
    int start = hashFunction(key);
    for (int probes = 0; probes < tableSize; probes++) {
        int i = (start + probes) % tableSize;
        if (hashSlots[i].state == 0) return false;
        if (hashSlots[i].state == 1 && hashSlots[i].key == key) {
            hashSlots[i].state = 2;                  // leave a tombstone so later keys stay reachable
            hashSlots[i].flight = nullptr;
            hashSlots[i].key = "";
            elementCount--;
            tombstoneCount++;
            return true;
        }
    }
    return false;
}

void HashTable::displayStats() const {
    cout << "---- Hash table statistics (linear probing) ----\n"
        << "Table size (prime) : " << tableSize << "\n"
        << "Stored flights     : " << elementCount << "\n"
        << "Tombstones         : " << tombstoneCount << "\n"
        << "Load factor        : " << loadFactor() << "\n"
        << "Collisions so far  : " << collisionCount << "\n"
        << "Longest probe chain: " << longestProbeLength << "\n";
}

//  Registration
Registration::~Registration() {
    while (headPointer) { Flight* next = headPointer->next; delete headPointer; headPointer = next; }
    while (crewHead) { CrewRecord* next = crewHead->next; delete crewHead; crewHead = next; }
}

bool Registration::addFlight(Flight* f) {
    if (f == nullptr || f->callsign.empty()) return false;
    if (hashTable.find(f->callsign) != nullptr) return false;     // already registered
    f->next = nullptr;
    if (!hashTable.insert(f->callsign, f)) return false;
    if (headPointer == nullptr) headPointer = tailPointer = f;                   // first flight in the list
    else { tailPointer->next = f; tailPointer = f; }                       // otherwise add at the tail
    flightCount++;
    return true;
}

bool Registration::removeFlight(const string& callsign) {
    Flight* previous = nullptr;
    Flight* current = headPointer;
    while (current != nullptr && current->callsign != callsign) { previous = current; current = current->next; }
    if (current == nullptr) return false;
    if (previous == nullptr) headPointer = current->next; else previous->next = current->next;
    if (current == tailPointer) tailPointer = previous;
    hashTable.remove(callsign);                                   // keep the hash table in sync
    delete current;
    flightCount--;
    return true;
}

Flight* Registration::findFlight(const string& callsign) const { return hashTable.find(callsign); }

Flight* Registration::findFlightLinear(const string& callsign) const {
    for (Flight* f = headPointer; f != nullptr; f = f->next)
        if (f->callsign == callsign) return f;
    return nullptr;
}

void Registration::updateAllFlights() {
    for (Flight* f = headPointer; f != nullptr; f = f->next)
        if (f->fuelRemaining > 0) f->fuelRemaining--;
}

void Registration::displayAllFlights() const {
    if (headPointer == nullptr) { cout << "(no active flights)\n"; return; }
    printFlightHeader();
    for (Flight* f = headPointer; f != nullptr; f = f->next) printFlightLine(f);
}

void Registration::addCrew(const string& id, const string& name, const string& role, const string& callsign) {
    CrewRecord* c = new CrewRecord();
    c->employeeID = id; c->name = name; c->role = role; c->assignedCallsign = callsign;

    if (crewHead == nullptr) crewHead = crewTail = c;
    else {
        crewTail->next = c;
        crewTail = c;
    }

    crewCount++;
}

void Registration::displayAllCrew() const {
    if (crewHead == nullptr) { cout << "(no crew records)\n"; return; }
    cout << padRight("ID", 9) << padRight("NAME", 26) << padRight("ROLE", 14) << "CALLSIGN\n";

    for (CrewRecord* c = crewHead; c != nullptr; c = c->next)
        cout << padRight(c->employeeID, 9) << padRight(c->name, 26) << padRight(c->role, 14) << c->assignedCallsign << "\n";
}

bool Registration::getPilotFor(const string& callsign, string& nameOut) const {
    for (CrewRecord* c = crewHead; c != nullptr; c = c->next)
        if (c->assignedCallsign == callsign && c->role == "Pilot") { nameOut = c->name; return true; }
    return false;
}

// Gives the name of the index-th crew member (used to pick a random pilot)
bool Registration::getCrewNameAt(int index, string& nameOut, bool pilotsOnly) const {
    int k = 0;
    for (CrewRecord* c = crewHead; c != nullptr; c = c->next) {
        if (pilotsOnly && c->role != "Pilot") continue;
        if (k == index) { nameOut = c->name; return true; }
        k++;
    }
    return false;
}

int Registration::countPilots() const {
    int n = 0;
    for (CrewRecord* c = crewHead; c != nullptr; c = c->next)
        if (c->role == "Pilot") n++;
    return n;
}

bool Registration::crewIdExists(const string& id) const {
    for (CrewRecord* c = crewHead; c != nullptr; c = c->next)
        if (c->employeeID == id) return true;
    return false;
}


// FlightQueue
FlightQueue::~FlightQueue() {
    while (queueFront != nullptr) { QNode* next = queueFront->next; delete queueFront; queueFront = next; }
}

void FlightQueue::enqueue(Flight* f) {
    if (f == nullptr) return;

    QNode* node = new QNode{ f, nullptr };

    if (queueRear == nullptr) queueFront = queueRear = node;      // queue was empty
    else {
        queueRear->next = node;
        queueRear = node;
    }
    elementCount++;
}

Flight* FlightQueue::dequeue() {
    if (queueFront == nullptr) return nullptr;
    QNode* node = queueFront;
    Flight* f = node->flight;
    queueFront = node->next;
    if (queueFront == nullptr) queueRear = nullptr;
    delete node;
    elementCount--;
    return f;
}

bool FlightQueue::removeFlight(Flight* f) {
    QNode* previous = nullptr;
    QNode* current = queueFront;
    while (current != nullptr && current->flight != f) { previous = current; current = current->next; }
    if (current == nullptr) return false;
    if (previous == nullptr) queueFront = current->next; else previous->next = current->next;
    if (current == queueRear) queueRear = previous;
    delete current;
    elementCount--;
    return true;
}

void FlightQueue::display() const {
    if (queueFront == nullptr) { cout << "  (normal queue is empty)\n"; return; }
    int position = 1;
    for (QNode* n = queueFront; n != nullptr; n = n->next, position++)
        cout << "  " << position << ". " << n->flight->callsign << " (" << n->flight->aircraftType
        << ", sector " << n->flight->currentSector << ", fuel " << n->flight->fuelRemaining << ")\n";
}

// FlightMinHeap

bool FlightMinHeap::moreUrgent(const Flight* a, const Flight* b) {
    if (a->priorityLevel != b->priorityLevel) return a->priorityLevel < b->priorityLevel;
    if (a->arrivalTick != b->arrivalTick) return a->arrivalTick < b->arrivalTick;
    return a->callsign < b->callsign;
}

void FlightMinHeap::grow() {                          // double the array when it is full
    Flight** bigger = new Flight * [arrayCapacity * 2];
    for (int i = 0; i < elementCount; i++) bigger[i] = storageData[i];
    delete[] storageData;
    storageData = bigger;
    arrayCapacity *= 2;
}

void FlightMinHeap::siftUp(int i) {                   // move a new item up while it beats its parent
    while (i > 0) {
        int parent = (i - 1) / 2;
        if (!moreUrgent(storageData[i], storageData[parent])) break;
        Flight* temp = storageData[i]; storageData[i] = storageData[parent]; storageData[parent] = temp;
        i = parent;
    }
}

void FlightMinHeap::siftDown(int i) {                 // push an item down until both children are less urgent
    while (true) {
        int left = 2 * i + 1, right = 2 * i + 2, best = i;

        if (left < elementCount && moreUrgent(storageData[left], storageData[best])) best = left;
        if (right < elementCount && moreUrgent(storageData[right], storageData[best])) best = right;
        if (best == i) break;

        Flight* temp = storageData[i]; storageData[i] = storageData[best]; storageData[best] = temp;
        i = best;
    }
}

void FlightMinHeap::insert(Flight* f) {
    if (f == nullptr) return;
    if (elementCount == arrayCapacity) grow();

    storageData[elementCount] = f;
    siftUp(elementCount);
    elementCount++;
}

Flight* FlightMinHeap::extractMin() {
    if (elementCount == 0) return nullptr;

    Flight* top = storageData[0];
    elementCount--;

    if (elementCount > 0) {
        storageData[0] = storageData[elementCount];
        siftDown(0);
    }
    return top;
}

bool FlightMinHeap::removeFlight(Flight* f) {
    int index = -1;
    for (int i = 0; i < elementCount; i++) if (storageData[i] == f) { index = i; break; }
    if (index == -1) return false;
    elementCount--;
    if (index != elementCount) {                            // fill the hole with the last item, then fix the heap
        storageData[index] = storageData[elementCount];
        siftUp(index);
        siftDown(index);
    }
    return true;
}

void FlightMinHeap::display() const {
    if (elementCount == 0) {
        cout << "  (no emergencies pending)\n";
        return;
    }

    FlightMinHeap copy;                               // pop from a copy so the real heap stays untouched
    for (int i = 0; i < elementCount; i++) copy.insert(storageData[i]);
    int position = 1;
    while (!copy.isEmpty()) {
        Flight* f = copy.extractMin();
        cout << "  " << position++ << ". [P" << f->priorityLevel << " " << priorityName(f->priorityLevel) << "] "
            << f->callsign << " (" << f->aircraftType << ", sector " << f->currentSector
            << ", arrived tick " << f->arrivalTick << ", fuel " << f->fuelRemaining << ")\n";
    }
}

// EmergencyLanding

Flight* EmergencyLanding::peekNextLanding() const {
    if (!normalFlightQueue.isEmpty()) return normalFlightQueue.front();    // the brief says: normal queue first
    return emergencyFlightHeap.peekMin();
}

Flight* EmergencyLanding::nextLanding() {
    if (!normalFlightQueue.isEmpty()) return normalFlightQueue.dequeue();
    return emergencyFlightHeap.extractMin();
}

void EmergencyLanding::insertByPriority(Flight* f) {
    if (f == nullptr) return;
    if (f->priorityLevel == PR_NORMAL) normalFlightQueue.enqueue(f);
    else emergencyFlightHeap.insert(f);
}

void EmergencyLanding::removeFlight(Flight* f) {
    if (!normalFlightQueue.removeFlight(f)) emergencyFlightHeap.removeFlight(f);
}

void EmergencyLanding::displayPending() const {
    cout << "Emergency heap (most urgent first):" << endl;
    emergencyFlightHeap.display();

    cout << "Normal landing queue (first come, first served):" << end;
    normalFlightQueue.display();
}

CommandHistory::~CommandHistory() {
    while (headPointer != nullptr) { CommandNode* next = headPointer->next; delete headPointer; headPointer = next; }
    while (stackTop != nullptr) { Snapshot* next = stackTop->next; delete stackTop; stackTop = next; }
}

void CommandHistory::logCommand(int tick, const string& action, const string& callsign, const string& detail) {
    CommandNode* node = new CommandNode{ nextIdentifier++, tick, action, callsign, detail, tailPointer, nullptr };
    if (tailPointer != nullptr) tailPointer->next = node; else headPointer = node;    // add at the end of the list
    tailPointer = node;
    elementCount++;
}

// Saves how the flight looks right now.
// The game calls this just before a command changes it.
void CommandHistory::pushSnapshot(const Flight* f, const string& action) {
    if (f == nullptr) return;
    Snapshot* s = new Snapshot();
    s->callsign = f->callsign;   s->actionName = action;
    s->runway = f->assignedRunway;  s->sector = f->currentSector;
    s->priority = f->priorityLevel; s->status = f->status;
    s->resolved = f->resolved;      s->emergencyStartTick = f->emergencyStartTick;
    s->routeLen = f->routeLen;      s->routeIdx = f->routeIdx;  s->hopTicksLeft = f->hopTicksLeft;
    for (int i = 0; i < MAX_ROUTE_LEN; i++) s->route[i] = f->route[i];
    s->next = stackTop;                                   // push onto the stack
    stackTop = s;
    undoStackSize++;
}

void CommandHistory::setTopDeltas(int credDelta, int resolvedDelta) {
    if (stackTop == nullptr) return;
    stackTop->credDelta = credDelta;
    stackTop->resolvedDelta = resolvedDelta;
}

bool CommandHistory::peekSnapshot(Snapshot& out) const {
    if (stackTop == nullptr) return false;
    out = *stackTop;
    out.next = nullptr;
    return true;
}

bool CommandHistory::undo(Registration& reg, Snapshot& restored) {
    if (stackTop == nullptr) return false;                // nothing to undo
    Snapshot* s = stackTop;                               // pop the newest snapshot
    stackTop = s->next;

    undoStackSize--;
    restored = *s;
    restored.next = nullptr;
    delete s;

    Flight* f = reg.findFlight(restored.callsign);
    if (f == nullptr) return false;                   // the flight has already landed
    f->assignedRunway = restored.runway;
    f->currentSector = restored.sector;

    f->priorityLevel = restored.priority;
    f->status = restored.status;

    f->resolved = restored.resolved;
    f->emergencyStartTick = restored.emergencyStartTick;

    f->routeLen = restored.routeLen;
    f->routeIdx = restored.routeIdx;

    f->hopTicksLeft = restored.hopTicksLeft;
    for (int i = 0; i < MAX_ROUTE_LEN; i++) f->route[i] = restored.route[i];
    return true;
}

void CommandHistory::displayHistory(int count) const {
    if (tailPointer == nullptr) {
        cout << "(no commands yet)\n";
        return;
    }
    int shown = 0;
    for (CommandNode* n = tailPointer; n != nullptr && shown < count; n = n->prev, shown++)   // newest to oldest
        cout << "  #" << n->id << " [tick " << n->tick << "] " << n->action
        << (n->callsign.empty() ? "" : " ") << n->callsign << (n->detail.empty() ? "" : " - ") << n->detail << "\n";
}

void CommandHistory::displayLastCommand() const {
    if (tailPointer == nullptr) {
        cout << "(no commands yet)\n";
        return;
    }
    cout << "Last command: #" << tailPointer->id << " [tick " << tailPointer->tick << "] " << tailPointer->action << " "
        << tailPointer->callsign << (tailPointer->detail.empty() ? "" : " - ") << tailPointer->detail << "\n";
}

