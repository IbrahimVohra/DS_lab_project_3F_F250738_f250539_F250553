#pragma once
#include "Common.h"

struct BSTNode {
    string   key;               // the callsign
    Flight* flight;
    BSTNode* left;
    BSTNode* right;
};

class BSTflight {
private:
    BSTNode* rootNode = nullptr;
    int elementCount = 0;
    BSTNode* insertNode(BSTNode* node, Flight* f, bool& inserted);
    BSTNode* removeNode(BSTNode* node, const string& key, bool& removed);
    void inorder(const BSTNode* node) const;
    void prefixWalk(const BSTNode* node, const string& prefix) const;
    int heightOf(const BSTNode* node) const;
    void destroy(BSTNode* node);
    BSTflight(const BSTflight&) = delete;
    BSTflight& operator=(const BSTflight&) = delete;
public:
    BSTflight() {}
    ~BSTflight() { destroyTree(); }
    bool insert(Flight* f);                       // false if the callsign is already there
    Flight* search(const string& callsign) const;
    bool remove(const string& callsign);          // needed when a flight lands
    void inorderTraversal() const;
    void displayByPrefix(const string& prefix) const;
    int height() const { return heightOf(rootNode); }
    int size() const { return elementCount; }
    void destroyTree();
};

struct AVLNode {
    string key;
    Flight* flight;
    AVLNode* left;
    AVLNode* right;
    int height;            // height of the subtree starting here (a leaf is 1)
};

class AVLflight {
private:
    AVLNode* rootNode = nullptr;
    int elementCount = 0;
    int leftLeftRotations = 0, rightRightRotations = 0, leftRightRotations = 0, rightLeftRotations = 0;    // counted for the demo

    int  h(const AVLNode* n) const { return n ? n->height : 0; }
    int  balanceFactor(const AVLNode* n) const { return n ? h(n->left) - h(n->right) : 0; }
    void updateHeight(AVLNode* n);

    // the four rotations
    AVLNode* rotateRight(AVLNode* y);
    AVLNode* rotateLeft(AVLNode* x);
    AVLNode* rotateLeftRight(AVLNode* n);
    AVLNode* rotateRightLeft(AVLNode* n);
    AVLNode* rebalance(AVLNode* n);

    AVLNode* insertNode(AVLNode* n, Flight* f, bool& inserted);
    AVLNode* removeNode(AVLNode* n, const string& key, bool& removed);
    void inorder(const AVLNode* n) const;
    void prefixWalk(const AVLNode* n, const string& prefix) const;
    void destroy(AVLNode* n);

    AVLflight(const AVLflight&) = delete;
    AVLflight& operator=(const AVLflight&) = delete;
public:
    AVLflight() {}
    ~AVLflight() { destroyTree(); }
    bool insert(Flight* f);
    Flight* search(const string& callsign) const;
    bool remove(const string& callsign);
    void inorderTraversal() const;
    void displayByPrefix(const string& prefix) const;
    int  height() const { return h(rootNode); }
    int  size() const { return elementCount; }
    void destroyTree();
    void displayRotationStats() const;
    int  totalRotations() const { return leftLeftRotations + rightRightRotations + leftRightRotations + rightLeftRotations; }
};
void runHeightComparisonDemo(const string& file);

struct AdjNode {                // one corridor in a vertex's adjacency list
    int to;
    int weight;
    bool enabled;           // false while a cyber attack has the corridor shut
    AdjNode* next;
};

class SpaceGraph {
private:
    string* sectorNames;
    int* sectorKinds;
    AdjNode** adjacencyLists;
    int** adjacencyMatrix;
    bool** disabledCorridors;        // which corridors are shut right now
    int elementCount = 0;
    int arrayCapacity;
    AdjNode* findEdge(int a, int b) const;
    SpaceGraph(const SpaceGraph&) = delete;
    SpaceGraph& operator=(const SpaceGraph&) = delete;
public:
    SpaceGraph(int capacity = MAX_SECTORS);
    ~SpaceGraph();

    int addSector(const string& name, int kind = SK_SECTOR);
    int getWeight(int from, int to) const;  // -1 if there is no open corridor
    bool addCorridor(int from, int to, int weight);             // fills both list and matrix
    bool addCorridor(const string& from, const string& to, int weight);
    void displayAdjacencyList() const;
    void displayAdjacencyMatrix() const;
    int  getSectorCount() const { return elementCount; }

    // helpers for the other modules
    int findSector(const string& name) const;
    const string& getSectorName(int i) const { return sectorNames[i]; }
    int getSectorKind(int i) const { return (i >= 0 && i < elementCount) ? sectorKinds[i] : -1; }
    bool isRunway(int i) const { int k = getSectorKind(i); return k == SK_RUNWAY || k == SK_EMERGENCY_RUNWAY; }
    bool isEmergencyRunway(int i) const { return getSectorKind(i) == SK_EMERGENCY_RUNWAY; }
    const AdjNode* neighbors(int v) const { return (v >= 0 && v < elementCount) ? adjacencyLists[v] : nullptr; }
    int getRawWeight(int a, int b) const;
    int getCorridorCount() const;

    // cyber attacks shut and reopen corridors
    bool setCorridorEnabled(int a, int b, bool enabled);
    bool isCorridorEnabled(int a, int b) const;
    void enableAllCorridors();

    
    bool validateNetwork(bool verbose) const;
};

class IntQueue {
private:
    int* storageData;
    int arrayCapacity, queueFront = 0, elementCount = 0;
    IntQueue(const IntQueue&) = delete;
    IntQueue& operator=(const IntQueue&) = delete;

public:
    IntQueue(int capacity = 16);
    ~IntQueue() { delete[] storageData; }
    void enqueue(int v);
    int  dequeue();
    bool isEmpty() const { return elementCount == 0; }
};

class IntStack {
private:
    struct Node { int value; Node* next; };
    Node* stackTop = nullptr;
    IntStack(const IntStack&) = delete;
    IntStack& operator=(const IntStack&) = delete;
public:
    IntStack() {}
    ~IntStack();
    void push(int v);
    int pop();
    bool isEmpty() const { return stackTop == nullptr; }
};

class RadarSweep {
private:
    const SpaceGraph& airspaceGraph;
    RadarSweep(const RadarSweep&) = delete;
    RadarSweep& operator=(const RadarSweep&) = delete;
public:
    RadarSweep(const SpaceGraph& g) : airspaceGraph(g) {}
    int bfsFrom(int source, bool print = true) const;
    void dfsFrom(int source) const;
    bool isReachable(int from, int to) const;
    bool isReachableDFS(int from, int to) const;
    int sectorsWithinHops(int source, int maxHops, bool print) const;
    bool searchMissingFlight(int lastKnownSector) const;      // using BFS
};