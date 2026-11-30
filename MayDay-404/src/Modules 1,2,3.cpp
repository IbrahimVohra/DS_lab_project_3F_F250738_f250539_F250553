#include "Student1.h"

//Module 1: Hash Table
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
    size_ = nextPrime(size < 11 ? 11 : size);     // the size must be prime
    slots_ = new Slot[size_];
}

HashTable::~HashTable() { delete[] slots_; }      // the flights belong to Registration, not to us

// Turns a callsign into a slot number: h = h * 31 + character (kept below the table size)
int HashTable::hashFunction(const string& key) const {
    int h = 0;

    for (size_t i = 0; i < key.size(); i++)
        h = (h * 31 + (unsigned char)key[i]) % size_;
    return h;
}

bool HashTable::insert(const string& key, Flight* flight) {
    if (key.empty() || !flight) return false;
    if (find(key)) return false;       // callsigns must be unique

    int start = hashFunction(key);
    int firstTombstone = -1;                      // a deleted slot we can reuse
    int target = -1;
    int probes = 0;
    while( probes < size_) {            // walk forward until we hit an empty slot
        int i = (start + probes) % size_;

        if (slots_[i].state == 0) { target = (firstTombstone != -1) ? firstTombstone : i; break; }

        if (slots_[i].state == 2 && firstTombstone == -1) firstTombstone = i;
        probes++;
    }
    if (target == -1) target = firstTombstone;    // no empty slot, maybe a deleted one
    if (target == -1) return false;               // table is completely full

    if (slots_[target].state == 2) tombstones_--;
    slots_[target].key = key;
    slots_[target].flight = flight;
    slots_[target].state = 1;
    count_++;

    if (probes > 0) collisions_++;
    if (probes + 1 > longestProbe_) longestProbe_ = probes + 1;
    return true;
}

Flight* HashTable::find(const string& key) const {
    int start = hashFunction(key);
    for (int probes = 0; probes < size_; probes++) {
        int i = (start + probes) % size_;
        if (slots_[i].state == 0) return nullptr;                       // empty slot: the key can't be further on
        if (slots_[i].state == 1 && slots_[i].key == key) return slots_[i].flight;
    }
    return nullptr;
}

int HashTable::probesFor(const string& key) const {
    int start = hashFunction(key);
    for (int probes = 0; probes < size_; probes++) {
        int i = (start + probes) % size_;
        if (slots_[i].state == 0) return probes + 1;
        if (slots_[i].state == 1 && slots_[i].key == key) return probes + 1;
    }
    return size_;
}

bool HashTable::remove(const string& key) {
    int start = hashFunction(key);
    for (int probes = 0; probes < size_; probes++) {
        int i = (start + probes) % size_;
        if (slots_[i].state == 0) return false;
        if (slots_[i].state == 1 && slots_[i].key == key) {
            slots_[i].state = 2;     // leave a tombstone so later keys stay reachable
            
            slots_[i].flight = nullptr;
            slots_[i].key = "";
            count_--;
            tombstones_++;
            return true;
        }
    }
    return false;
}

void HashTable::displayStats() const {
    cout << "---- Hash table statistics (linear probing) ----\n"
        << "Table size (prime) : " << size_ << endl
        << "Stored flights     : " << count_ << endl
        << "Tombstones         : " << tombstones_ << endl
        << "Load factor        : " << loadFactor() << endl
        << "Collisions so far  : " << collisions_ << endl
        << "Longest probe chain: " << longestProbe_ << endl;
}

//Class Registration Implementation
Registration::~Registration() {
    while (head_) {
        Flight* next = head_->next;
        delete head_;
        head_ = next;
    }
    while (crewHead_) {
        CrewRecord* next = crewHead_->next;
        delete crewHead_;
        crewHead_ = next;
    }
}

bool Registration::addFlight(Flight* f) {
    if (f == nullptr || f->callsign.empty()) return false;
    if (table_.find(f->callsign) != nullptr) return false;     // already registered

    f->next = nullptr;
    if (!table_.insert(f->callsign, f)) return false;
    if (!head_) head_ = tail_ = f;                   // first flight in the list
    else {
        tail_->next = f;
        tail_ = f;
    }
    flightCount_++;

    return true;
}

bool Registration::removeFlight(const string& callsign) {
    Flight* previous = nullptr;
    Flight* current = head_;
    while (current && current->callsign != callsign) { previous = current; current = current->next; }
    if (!current) return false;
    if (!previous) head_ = current->next;
    else previous->next = current->next;

    if (current == tail_) tail_ = previous;
    table_.remove(callsign);                                 // keep the hash table in sync

    delete current;

    flightCount_--;
    return true;
}

Flight* Registration::findFlight(const string& callsign) const { return table_.find(callsign); }

Flight* Registration::findFlightLinear(const string& callsign) const {
    for (Flight* f = head_; f != nullptr; f = f->next)
        if (f->callsign == callsign) return f;
    return nullptr;
}

void Registration::updateAllFlights() {
    for (Flight* f = head_; f != nullptr; f = f->next)
        if (f->fuelRemaining > 0) f->fuelRemaining--;
}

void Registration::displayAllFlights() const {
    if (!head_) { cout << "(no active flights)\n"; return; }
    printFlightHeader();

    for (Flight* f = head_; f != nullptr; f = f->next) printFlightLine(f);
}

void Registration::addCrew(const string& id, const string& name, const string& role, const string& callsign) {
    CrewRecord* c = new CrewRecord();

    c->employeeID = id; c->name = name; c->role = role; c->assignedCallsign = callsign;
    if (!crewHead_) crewHead_ = crewTail_ = c;
    else { crewTail_->next = c; crewTail_ = c; }

    crewCount_++;
}

void Registration::displayAllCrew() const {
    if (!crewHead_) { cout << "(no crew records)\n"; return; }
    cout << padRight("ID", 9) << padRight("NAME", 26) << padRight("ROLE", 14) << "CALLSIGN\n";

    for (CrewRecord* c = crewHead_; c != nullptr; c = c->next)
        cout << padRight(c->employeeID, 9) << padRight(c->name, 26) << padRight(c->role, 14) << c->assignedCallsign << "\n";
}

bool Registration::getPilotFor(const string& callsign, string& nameOut) const {
    for (CrewRecord* c = crewHead_; c != nullptr; c = c->next)
        if (c->assignedCallsign == callsign && c->role == "Pilot") { nameOut = c->name; return true; }
    return false;
}

// Gives the name of the index-th crew member (used to pick a random pilot)
bool Registration::getCrewNameAt(int index, string& nameOut, bool pilotsOnly) const {
    int k = 0;

    for (CrewRecord* c = crewHead_; c != nullptr; c = c->next) {
        if (pilotsOnly && c->role != "Pilot") continue;
        if (k == index) { nameOut = c->name; return true; }
        k++;
    }
    return false;
}

int Registration::countPilots() const {
    int n = 0;
    for (CrewRecord* c = crewHead_; c != nullptr; c = c->next)
        if (c->role == "Pilot") n++;
    return n;
}

bool Registration::crewIdExists(const string& id) const {
    for (CrewRecord* c = crewHead_; c != nullptr; c = c->next)
        if (c->employeeID == id) return true;
    return false;
}

// FlightQueue FIFO

FlightQueue::~FlightQueue() {
    while (front_) {
        QNode* next = front_->next;
        delete front_;
        front_ = next;
    }
}

void FlightQueue::enqueue(Flight* f) {
    if (!f) return;

    QNode* node = new QNode{ f, nullptr };
    if (!rear_) front_ = rear_ = node;      // queue was empty
    else {
        rear_->next = node;
        rear_ = node;
    }        // join the back of the line

    count_++;
}

Flight* FlightQueue::dequeue() {
    if (!front_) return nullptr;
    QNode* node = front_;

    Flight* f = node->flight;
    front_ = node->next;

    if (!front_) rear_ = nullptr;
    delete node;
    count_--;

    return f;
}

bool FlightQueue::removeFlight(Flight* f) {
    QNode* previous = nullptr;
    QNode* current = front_;

    while (current && current->flight != f) {
        previous = current;
        current = current->next;
    }

    if (!current) return false;
    if (!previous) front_ = current->next; else previous->next = current->next;
    if (current == rear_) rear_ = previous;
    delete current;

    count_--;
    return true;
}

void FlightQueue::display() const {
    if (!front_) {
        cout << "  (normal queue is empty)\n";
        return;
    }
    int position = 1;
    for (QNode* n = front_; n != nullptr; n = n->next, position++)
        cout << "  " << position << ". " << n->flight->callsign << " (" << n->flight->aircraftType
        << ", sector " << n->flight->currentSector << ", fuel " << n->flight->fuelRemaining << ")\n";
}
