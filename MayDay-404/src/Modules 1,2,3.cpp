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
            slots_[i].state = 2;                  // leave a tombstone so later keys stay reachable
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