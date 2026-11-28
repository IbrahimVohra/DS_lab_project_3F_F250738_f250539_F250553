#pragma once
#include "Common.h"

// MODULE 1 - Aircraft & Crew Registry

// Hash table that finds a flight by callsign almost instantly.
// Collisions are handled by linear probing
class HashTable {
private:
    struct Slot {
        string  key;
        Flight* flight = nullptr;
        int     state = 0;                  // 0 = empty, 1 = used, 2 = deleted
    };
    Slot* slots_;
    int   size_;                            // always a prime number
    int   count_ = 0;                       // slots in use
    int   tombstones_ = 0;
    long  collisions_ = 0;                  // inserts that did not land in their first slot
    int   longestProbe_ = 0;

    int  hashFunction(const string& key) const;
    static bool isPrime(int n);
    static int  nextPrime(int n);
    HashTable(const HashTable&) = delete;   // owns raw memory
    HashTable& operator= (const HashTable&) = delete;
public:
    explicit HashTable(int size = 101);
    ~HashTable();
    bool    insert(const string& key, Flight* flight);   // false if the key already exists
    Flight* find(const string& key) const;               
    bool    remove(const string& key);
    int     probesFor(const string& key) const;          // how many slots a lookup looks to
    void    displayStats() const;
    int     getCount() const { return count_; }
    int     getSize() const { return size_; }
    double  loadFactor() const { return (double)count_ / size_; }
};
