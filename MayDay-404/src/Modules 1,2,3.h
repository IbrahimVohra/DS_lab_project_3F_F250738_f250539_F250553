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

// The registry: a singly linked list of flights plus a list of crew.
class Registration {
private:
    Flight* head_ = nullptr;
    Flight* tail_ = nullptr;
    int     flightCount_ = 0;
    int     crewCount_ = 0;

    CrewRecord* crewHead_ = nullptr;
    CrewRecord* crewTail_ = nullptr;
    HashTable table_;

    Registration(const Registration&) = delete;
    Registration& operator=(const Registration&) = delete;
public:
    Registration() : table_(101) {}
    ~Registration();

    bool    addFlight(Flight* f);                        // adds at the tail and in the hash table
    bool    removeFlight(const string& callsign);        // removes from both and deletes the flight

    Flight* findFlight(const string& callsign) const;    // fast lookup through the hash table
    Flight* findFlightLinear(const string& callsign) const;   // slow lookup by walking the list

    void    updateAllFlights();                          // one tick passes: every flight burns 1 fuel
    void    displayAllFlights() const;

    int     getFlightCount() const { return flightCount_; }
    Flight* head() const { return head_; }               // lets other code walk the list
    void    displayHashStats() const { table_.displayStats(); }
    int     lookupProbes(const string& callsign) const { return table_.probesFor(callsign); }

    void addCrew(const string& id, const string& name, const string& role, const string& callsign);
    void displayAllCrew() const;
    int  getCrewCount() const { return crewCount_; }

    bool getPilotFor(const string& callsign, string& nameOut) const;

    bool getCrewNameAt(int index, string& nameOut, bool pilotsOnly) const;
    int  countPilots() const;

    bool crewIdExists(const string& id) const;
};

// MODULE 2: Landing & Emergency Dispatch

// First come, first served line for routine arrivals (linked list inside)
class FlightQueue {
private:
    struct QNode { Flight* flight; QNode* next; };
    QNode* front_ = nullptr;
    QNode* rear_ = nullptr;
    int    count_ = 0;

    FlightQueue(const FlightQueue&) = delete;
    FlightQueue& operator=(const FlightQueue&) = delete;
public:
	FlightQueue() {} // flight constructor
    ~FlightQueue();

    void    enqueue(Flight* f);
    Flight* dequeue();                      
    Flight* front() const { return front_ ? front_->flight : nullptr; }
    bool    isEmpty() const { return count_ == 0; }
    int     size() const { return count_; }
    bool    removeFlight(Flight* f); 
    void    display() const;
};
