#include "Modules_4,5,6,7.h"

BSTNode* BSTflight::insertNode(BSTNode* node, Flight* f, bool& inserted) {
    if (node == nullptr) {                            
        inserted = true;
        return new BSTNode{ f->callsign, f, nullptr, nullptr };
    }
    if (f->callsign < node->key) node->left = insertNode(node->left, f, inserted);
    else if (f->callsign > node->key) node->right = insertNode(node->right, f, inserted);
    else inserted = false;                           
    return node;
}

bool BSTflight::insert(Flight* f) {
    if (f == nullptr) return false;
    bool inserted = false;
    rootNode = insertNode(rootNode, f, inserted);
    if (inserted) elementCount++;
    return inserted;
}

Flight* BSTflight::search(const string& callsign) const {
    const BSTNode* current = rootNode;
    while (current != nullptr) {                      
        if (callsign == current->key) return current->flight;
        current = (callsign < current->key) ? current->left : current->right;
    }
    return nullptr;
}

BSTNode* BSTflight::removeNode(BSTNode* node, const string& key, bool& removed) {
    if (node == nullptr) return nullptr;
    if (key < node->key) node->left = removeNode(node->left, key, removed);
    else if (key > node->key) node->right = removeNode(node->right, key, removed);
    else {
        removed = true;
        if (node->left == nullptr)  { BSTNode* r = node->right; delete node; return r; }
        if (node->right == nullptr) { BSTNode* l = node->left;  delete node; return l; }
        
        BSTNode* successor = node->right;             
        while (successor->left != nullptr) successor = successor->left;
        
        node->key = successor->key;
        node->flight = successor->flight;
        
        bool ignored = false;
        node->right = removeNode(node->right, successor->key, ignored);
    }
    return node;
}

bool BSTflight::remove(const string& callsign) {
    bool removed = false;
    rootNode = removeNode(rootNode, callsign, removed);
   
    if (removed) elementCount--;
    return removed;
}

void BSTflight::inorder(const BSTNode* node) const {    
    if (node == nullptr) return;
    inorder(node->left);
   
    cout << "  " << node->flight->callsign << " | " << node->flight->aircraftType << " | "
         << node->flight->currentSector << " | P" << node->flight->priorityLevel << "\n";
    inorder(node->right);
}

void BSTflight::inorderTraversal() const {
    if (rootNode == nullptr) { cout << "  (manifest is empty)\n"; return; }
    inorder(rootNode);
}

void BSTflight::prefixWalk(const BSTNode* node, const string& prefix) const {
    if (node == nullptr) return;
    prefixWalk(node->left, prefix);
    
    if (node->key.find(prefix) == 0) cout << "  " << node->flight->callsign << " | " << node->flight->aircraftType << "\n";
    prefixWalk(node->right, prefix);
}

void BSTflight::displayByPrefix(const string& prefix) const { prefixWalk(rootNode, prefix); }

int BSTflight::heightOf(const BSTNode* node) const {
    if (node == nullptr) return 0;
    
    int l = heightOf(node->left), r = heightOf(node->right);
    return 1 + (l > r ? l : r);
}

void BSTflight::destroy(BSTNode* node) {              
    if (node == nullptr) return;
   
    destroy(node->left);
    destroy(node->right);
    
    delete node;
}

void BSTflight::destroyTree() { destroy(rootNode); rootNode = nullptr; elementCount = 0; }

void AVLflight::updateHeight(AVLNode* n) {
    int l = h(n->left), r = h(n->right);
    
    n->height = 1 + (l > r ? l : r);
}
//RR case: left rotation
AVLNode* AVLflight::rotateRight(AVLNode* y) {
    AVLNode* x = y->left;
    y->left = x->right;
    x->right = y;
    
    updateHeight(y);                                  
    updateHeight(x);
    return x;
}
//LL case: right rotation
AVLNode* AVLflight::rotateLeft(AVLNode* x) {
    AVLNode* y = x->right;
    x->right = y->left;
    y->left = x;
    updateHeight(x);
    updateHeight(y);
    return y;
}

//LR case
AVLNode* AVLflight::rotateLeftRight(AVLNode* n) {
    n->left = rotateLeft(n->left);
    return rotateRight(n);
}

//RL case
AVLNode* AVLflight::rotateRightLeft(AVLNode* n) {
    n->right = rotateRight(n->right);
    return rotateLeft(n);
}

AVLNode* AVLflight::rebalance(AVLNode* n) {
    updateHeight(n);
    int balance = balanceFactor(n);
    if (balance > 1) {                                // too heavy on the left
       
        if (balanceFactor(n->left) >= 0) { 
            leftLeftRotations++; 
            return rotateRight(n);
        }
        
        leftRightRotations++; 
        return rotateLeftRight(n);
    }
    if (balance < -1) {                               // too heavy on the right
        if (balanceFactor(n->right) <= 0) { 
            rightRightRotations++; 
            return rotateLeft(n); 
        }

        rightLeftRotations++; 
        return rotateRightLeft(n);
    }
    return n;                                         // already balanced
}

AVLNode* AVLflight::insertNode(AVLNode* n, Flight* f, bool& inserted) {
    if (n == nullptr) {
        inserted = true;
        return new AVLNode{ f->callsign, f, nullptr, nullptr, 1 };
    }
    if (f->callsign < n->key) n->left = insertNode(n->left, f, inserted);
    else if (f->callsign > n->key) n->right = insertNode(n->right, f, inserted);
    else { inserted = false; return n; }
    return rebalance(n);                              // on the way back up, fix any lean
}

bool AVLflight::insert(Flight* f) {
    if (f == nullptr) return false;
    
    bool inserted = false;
    rootNode = insertNode(rootNode, f, inserted);
   
    if (inserted) elementCount++;
    return inserted;
}

Flight* AVLflight::search(const string& callsign) const {
    const AVLNode* current = rootNode;
    while (current != nullptr) {
        if (callsign == current->key) return current->flight;
        current = (callsign < current->key) ? current->left : current->right;
    }
    return nullptr;
}

AVLNode* AVLflight::removeNode(AVLNode* n, const string& key, bool& removed) {
    if (n == nullptr) return nullptr;
    
    if (key < n->key) n->left = removeNode(n->left, key, removed);
    else if (key > n->key) n->right = removeNode(n->right, key, removed);
    else {
        removed = true;
        
        if (n->left == nullptr)  { AVLNode* r = n->right; delete n; return r; }
        if (n->right == nullptr) { AVLNode* l = n->left;  delete n; return l; }
        
        AVLNode* successor = n->right;
        while (successor->left != nullptr) successor = successor->left;
        n->key = successor->key;
        n->flight = successor->flight;
        
        bool ignored = false;
        n->right = removeNode(n->right, successor->key, ignored);
    }
    return rebalance(n);
}

bool AVLflight::remove(const string& callsign) {
    bool removed = false;
    rootNode = removeNode(rootNode, callsign, removed);
    
    if (removed) elementCount--;
    return removed;
}

void AVLflight::inorder(const AVLNode* n) const {
    if (n == nullptr) return;
    inorder(n->left);
    
    cout << "  " << n->flight->callsign << " | " << n->flight->aircraftType << " | "
         << n->flight->currentSector << " | P" << n->flight->priorityLevel << "\n";
    inorder(n->right);
}

void AVLflight::inorderTraversal() const {
    if (rootNode == nullptr) { 
        cout << "  (index is empty)\n"; 
        return; 
    }
    inorder(rootNode);
}

void AVLflight::prefixWalk(const AVLNode* n, const string& prefix) const {
    if (n == nullptr) return;
    prefixWalk(n->left, prefix);
    
    if (n->key.find(prefix) == 0) cout << "  " << n->flight->callsign << " | " << n->flight->aircraftType << "\n";
    prefixWalk(n->right, prefix);
}

void AVLflight::displayByPrefix(const string& prefix) const { prefixWalk(rootNode, prefix); }

void AVLflight::destroy(AVLNode* n) {
    if (n == nullptr) return;
    destroy(n->left);
    destroy(n->right);
    delete n;
}

void AVLflight::destroyTree() { destroy(rootNode); rootNode = nullptr; elementCount = 0; }

void AVLflight::displayRotationStats() const {
    cout << "AVL rotations -> LL(right): " << leftLeftRotations << "  RR(left): " << rightRightRotations
         << "  LR: " << leftRightRotations << "  RL: " << rightLeftRotations << "\n";
}

void runHeightComparisonDemo(const string& file) {
    const int WANTED = 15;
    string names[64];
    int n = 0;

    ifstream in(file.c_str());                        // one callsign per line, '#' lines are comments
    string line;
    while (in.good() && n < 64 && readLine(in, line)) {
        line = trim(line);
        
        if (!line.empty() && line[0] != '#') names[n++] = line;
    }
    if (n < WANTED) {                                 // file missing or too short: make BB-101 ... BB-115
        n = 0;
        for (int i = 0; i < WANTED; i++) names[n++] = "BB-" + to_string(101 + i);
    }

    Flight* temp = new Flight[n];      
    BSTflight bst;
    AVLflight avl;
    cout << "Inserting " << n << " callsigns in ALPHABETICAL order into the BST and the AVL tree...\n";
    cout << padRight("Inserted", 12) << padRight("BST height", 12) << "AVL height\n";
    for (int i = 0; i < n; i++) {
        temp[i].callsign = names[i];
        bst.insert(&temp[i]);
        avl.insert(&temp[i]);
        cout << padRight(names[i], 12) << padRight(to_string(bst.height()), 12) << avl.height() << "\n";
    }
    cout << "----------------------------------------\n"
         << "FINAL  BST height = " << bst.height() << "   (sorted input turns it into a linked list)\n"
         << "FINAL  AVL height = " << avl.height() << "   (stays close to log2(" << n << "))\n";
    avl.displayRotationStats();
    delete[] temp;
}

SpaceGraph::SpaceGraph(int capacity) {
    arrayCapacity = (capacity > MAX_SECTORS) ? MAX_SECTORS : capacity;
    sectorNames = new string[arrayCapacity];
    sectorKinds = new int[arrayCapacity];
    adjacencyLists = new AdjNode*[arrayCapacity];
    adjacencyMatrix = new int*[arrayCapacity];                    // the matrix is a 2D dynamic array
    disabledCorridors = new bool*[arrayCapacity];
    
    for (int i = 0; i < arrayCapacity; i++) {
        sectorKinds[i] = SK_SECTOR;
        
        adjacencyLists[i] = nullptr;
        adjacencyMatrix[i] = new int[arrayCapacity];
        disabledCorridors[i] = new bool[arrayCapacity];
        
        for (int j = 0; j < arrayCapacity; j++) 
            adjacencyMatrix[i][j] = 0; disabledCorridors[i][j] = false; 
    }
}

SpaceGraph::~SpaceGraph() {
    for (int i = 0; i < arrayCapacity; i++) {
        AdjNode* current = adjacencyLists[i];
        while (current != nullptr) { AdjNode* next = current->next; delete current; current = next; }
        delete[] adjacencyMatrix[i];
        delete[] disabledCorridors[i];
    }
    delete[] adjacencyLists; delete[] adjacencyMatrix; delete[] disabledCorridors;
    delete[] sectorNames; delete[] sectorKinds;
}

int SpaceGraph::findSector(const string& name) const {
    for (int i = 0; i < elementCount; i++)
        if (equalsIgnoreCase(sectorNames[i], name)) return i;
    return -1;
}

int SpaceGraph::addSector(const string& name, int kind) {
    int existing = findSector(name);
    if (existing != -1) return existing;              // already there
    if (elementCount >= arrayCapacity || name.empty()) return -1;
    
    sectorNames[elementCount] = name;
    sectorKinds[elementCount] = kind;
    
    adjacencyLists[elementCount] = nullptr;
    return elementCount++;
}

AdjNode* SpaceGraph::findEdge(int a, int b) const {
    if (a < 0 || a >= elementCount || b < 0 || b >= elementCount) return nullptr;
    for (AdjNode* n = adjacencyLists[a]; n != nullptr; n = n->next)
        if (n->to == b) return n;
    return nullptr;
}

bool SpaceGraph::addCorridor(int from, int to, int weight) {
    if (from < 0 || from >= elementCount || to < 0 || to >= elementCount || from == to || weight <= 0) return false;
    AdjNode* existing = findEdge(from, to);
    
    if (existing != nullptr) {                        // corridor exists already: just change its weight
        existing->weight = weight;
        findEdge(to, from)->weight = weight;
    } 
    else {                                          // corridors work both ways, so add two list entries
        adjacencyLists[from] = new AdjNode{ to, weight, true, adjacencyLists[from] };
        adjacencyLists[to] = new AdjNode{ from, weight, true, adjacencyLists[to] };
    }
    adjacencyMatrix[from][to] = adjacencyMatrix[to][from] = weight;   // keep the matrix in step with the lists
    disabledCorridors[from][to] = disabledCorridors[to][from] = false;
    return true;
}

bool SpaceGraph::addCorridor(const string& from, const string& to, int weight) {
    return addCorridor(findSector(from), findSector(to), weight);
}

int SpaceGraph::getWeight(int from, int to) const {
    if (from < 0 || from >= elementCount || to < 0 || to >= elementCount) return -1;
    if (adjacencyMatrix[from][to] == 0 || disabledCorridors[from][to]) return -1;
    return adjacencyMatrix[from][to];
}

int SpaceGraph::getRawWeight(int a, int b) const {
    if (a < 0 || a >= elementCount || b < 0 || b >= elementCount) return 0;
    return adjacencyMatrix[a][b];
}

int SpaceGraph::getCorridorCount() const {
    int total = 0;
    for (int i = 0; i < elementCount; i++)
        for (int j = i + 1; j < elementCount; j++)
            if (adjacencyMatrix[i][j] > 0) total++;
    return total;
}

bool SpaceGraph::setCorridorEnabled(int a, int b, bool enabled) {
    AdjNode* forward = findEdge(a, b);
    AdjNode* backward = findEdge(b, a);
    
    if (!forward || !backward) return false;
   
    forward->enabled = backward->enabled = enabled;
    disabledCorridors[a][b] = disabledCorridors[b][a] = !enabled;
    return true;
}

bool SpaceGraph::isCorridorEnabled(int a, int b) const {
    AdjNode* e = findEdge(a, b);
    return e != nullptr && e->enabled;
}

void SpaceGraph::enableAllCorridors() {
    for (int i = 0; i < elementCount; i++) {
        for (AdjNode* n = adjacencyLists[i]; n != nullptr; n = n->next) n->enabled = true;
        for (int j = 0; j < elementCount; j++) disabledCorridors[i][j] = false;
    }
}

void SpaceGraph::displayAdjacencyList() const {
    cout << "---- Adjacency list ----\n";
    for (int i = 0; i < elementCount; i++) {
        cout << "[" << padLeft(to_string(i), 2) << "] " << padRight(sectorNames[i], 22) << "-> ";
        for (AdjNode* n = adjacencyLists[i]; n != nullptr; n = n->next)
            cout << "[" << sectorNames[n->to] << " (" << n->weight << ")" << (n->enabled ? "" : " DISABLED") << "] ";
        cout << "\n";
    }
}

void SpaceGraph::displayAdjacencyMatrix() const {
    cout << "---- Adjacency matrix ----\n    ";
    for (int j = 0; j < elementCount; j++) cout << padLeft(to_string(j), 3);
    cout << "\n";
    
    for (int i = 0; i < elementCount; i++) {
        cout << padLeft(to_string(i), 3) << " ";
        
        for (int j = 0; j < elementCount; j++) {
            if (adjacencyMatrix[i][j] == 0) cout << "  .";
            else if (disabledCorridors[i][j]) cout << "  X";
            else cout << padLeft(to_string(adjacencyMatrix[i][j]), 3);
        }
        cout << "  " << sectorNames[i] << "\n";
    }
}

bool SpaceGraph::validateNetwork(bool verbose) const {
    bool allGood = true;
    int tower = findSector("Control Tower");

    // Rule 1: every sector can reach at least one runway
    bool everyoneReaches = true;
    for (int s = 0; s < elementCount; s++) {
        if (isRunway(s)) continue;
        bool visited[MAX_SECTORS];
       
        memset(visited, 0, sizeof(visited));
        IntQueue queue;
        queue.enqueue(s);
        
        visited[s] = true;
        bool foundRunway = false;
        
        while (!queue.isEmpty() && !foundRunway) {
            int u = queue.dequeue();
            if (isRunway(u)) { foundRunway = true; break; }
            for (AdjNode* n = adjacencyLists[u]; n != nullptr; n = n->next)
                if (!visited[n->to]) { visited[n->to] = true; queue.enqueue(n->to); }
        }
        if (!foundRunway) { everyoneReaches = false; if (verbose) cout << "  FAIL: " << sectorNames[s] << " cannot reach any runway\n"; }
    }
    if (verbose) cout << (everyoneReaches ? "  PASS" : "  FAIL") << ": every sector reaches at least one runway\n";
    allGood = allGood && everyoneReaches;

    // Rule 2: at least one sector is two or more hops away from the tower
    bool farSector = false;
    if (tower != -1) {
        int hops[MAX_SECTORS];
        
        for (int i = 0; i < elementCount; i++) hops[i] = -1;
        IntQueue queue;
        queue.enqueue(tower);
        hops[tower] = 0;
       
        while (!queue.isEmpty()) {
            int u = queue.dequeue();
            for (AdjNode* n = adjacencyLists[u]; n != nullptr; n = n->next)
                if (hops[n->to] == -1) { hops[n->to] = hops[u] + 1; queue.enqueue(n->to); }
        }
        for (int i = 0; i < elementCount; i++) if (hops[i] >= 2 && !isRunway(i)) farSector = true;
    }
    if (verbose) cout << (farSector ? "  PASS" : "  FAIL") << ": at least one sector needs two or more hops\n";
    allGood = allGood && farSector;

    // Rule 3: the Restricted Zone only touches Alpha Tree
    bool restrictedOk = true;
    int alpha = findSector("Alpha Tree");
    for (int i = 0; i < elementCount; i++) {
        if (sectorKinds[i] != SK_RESTRICTED) continue;
        
        int neighbourCount = 0, onlyNeighbour = -1;
        for (AdjNode* n = adjacencyLists[i]; n != nullptr; n = n->next) { neighbourCount++; onlyNeighbour = n->to; }
        
        if (neighbourCount != 1 || onlyNeighbour != alpha) restrictedOk = false;
    }
    if (verbose) cout << (restrictedOk ? "  PASS" : "  FAIL") << ": Restricted Zone only touches Alpha Tree\n";
    allGood = allGood && restrictedOk;

    // Rule 4: the weights are not all the same (otherwise shortest path means nothing)
    bool varied = false;
    int firstWeight = -1;
    for (int i = 0; i < elementCount && !varied; i++)
        for (AdjNode* n = adjacencyLists[i]; n != nullptr; n = n->next) {
           
            if (firstWeight == -1) firstWeight = n->weight;
            else if (n->weight != firstWeight) { varied = true; break; }
        }
    if (verbose) cout << (varied ? "  PASS" : "  FAIL") << ": corridor weights are not all equal\n";
    
    allGood = allGood && varied;
    return allGood;
}



IntQueue::IntQueue(int capacity) {
    arrayCapacity = (capacity < 4) ? 4 : capacity;
    storageData = new int[arrayCapacity];
}

void IntQueue::enqueue(int v) {
    if (elementCount == arrayCapacity) {                        
        int* bigger = new int[arrayCapacity * 2];
        for (int i = 0; i < elementCount; i++) bigger[i] = storageData[(queueFront + i) % arrayCapacity];
        delete[] storageData;
        
        storageData = bigger;
        queueFront = 0;
        arrayCapacity *= 2;
    }

    storageData[(queueFront + elementCount) % arrayCapacity] = v;
    elementCount++;
}

int IntQueue::dequeue() {
    if (elementCount == 0) return -1;
    int v = storageData[queueFront];
    
    queueFront = (queueFront + 1) % arrayCapacity;
    elementCount--;
    return v;
}

IntStack::~IntStack() { while (stackTop != nullptr) { Node* next = stackTop->next; delete stackTop; stackTop = next; } }
void IntStack::push(int v) { stackTop = new Node{ v, stackTop }; }
int IntStack::pop() {
    if (stackTop == nullptr) return -1;
    Node* node = stackTop;
    
    int v = node->value;
    stackTop = node->next;
    delete node;
    return v;
}

int RadarSweep::bfsFrom(int source, bool print) const {
    int n = airspaceGraph.getSectorCount();
    if (source < 0 || source >= n) return 0;
    bool visited[MAX_SECTORS];
   
    memset(visited, 0, sizeof(visited));
    int level[MAX_SECTORS];
    
    IntQueue queue;
    queue.enqueue(source);
    
    visited[source] = true;
    level[source] = 0;
    
    int visitedCount = 0, currentLevel = -1;

    while (!queue.isEmpty()) {
        int u = queue.dequeue();
        visitedCount++;
        if (print) {
            if (level[u] != currentLevel) {           // a new level starts on a new line
                currentLevel = level[u];
                cout << (visitedCount > 1 ? "\n" : "") << "  Level " << currentLevel << ": ";
            } else cout << ", ";
            cout << airspaceGraph.getSectorName(u);
        }
        for (const AdjNode* e = airspaceGraph.neighbors(u); e != nullptr; e = e->next)
            if (e->enabled && !visited[e->to]) {      // 'visited' stops us going round in circles
                visited[e->to] = true;
                level[e->to] = level[u] + 1;
                queue.enqueue(e->to);
            }
    }
    if (print) cout << "\n  Visited " << visitedCount << " of " << n << " vertices.\n";
    return visitedCount;
}

void RadarSweep::dfsFrom(int source) const {
    int n = airspaceGraph.getSectorCount();
    
    if (source < 0 || source >= n) return;
    bool visited[MAX_SECTORS];
    
    memset(visited, 0, sizeof(visited));
    IntStack stack;
    stack.push(source);
    
    int step = 0;
    cout << "  DFS order: ";
    while (!stack.isEmpty()) {
        int u = stack.pop();
        
        if (visited[u]) continue;
        visited[u] = true;
        
        cout << (step++ ? " -> " : "") << airspaceGraph.getSectorName(u);
        
        // push neighbours in reverse so the first neighbour is the next one explored
        int unvisited[MAX_SECTORS], k = 0;
        
        for (const AdjNode* e = airspaceGraph.neighbors(u); e != nullptr; e = e->next)
            if (e->enabled && !visited[e->to]) unvisited[k++] = e->to;
        
        for (int i = k - 1; i >= 0; i--) stack.push(unvisited[i]);
    }
    cout << "\n";
}

bool RadarSweep::isReachable(int from, int to) const {
    int n = airspaceGraph.getSectorCount();
    
    if (from < 0 || from >= n || to < 0 || to >= n) return false;
    bool visited[MAX_SECTORS];
    
    memset(visited, 0, sizeof(visited));
    IntQueue queue;
    queue.enqueue(from);
    
    visited[from] = true;
    while (!queue.isEmpty()) {
        int u = queue.dequeue();
    
        if (u == to) return true;
        for (const AdjNode* e = airspaceGraph.neighbors(u); e != nullptr; e = e->next)
            if (e->enabled && !visited[e->to]) { visited[e->to] = true; queue.enqueue(e->to); }
    }
    return false;
}

bool RadarSweep::isReachableDFS(int from, int to) const {
    int n = airspaceGraph.getSectorCount();
    
    if (from < 0 || from >= n || to < 0 || to >= n) return false;
    bool visited[MAX_SECTORS];
    
    memset(visited, 0, sizeof(visited));
    IntStack stack;
    stack.push(from);
    
    while (!stack.isEmpty()) {
        int u = stack.pop();
        if (visited[u]) continue;
        visited[u] = true;
    
        if (u == to) return true;
        for (const AdjNode* e = airspaceGraph.neighbors(u); e != nullptr; e = e->next)
            if (e->enabled && !visited[e->to]) stack.push(e->to);
    }
    return false;
}

// Lists the sectors that are at most maxHops corridors away from 'source'
int RadarSweep::sectorsWithinHops(int source, int maxHops, bool print) const {
    int n = airspaceGraph.getSectorCount();
    
    if (source < 0 || source >= n) return 0;
    int hops[MAX_SECTORS];
    
    for (int i = 0; i < n; i++) hops[i] = -1;
    IntQueue queue;
    queue.enqueue(source);
    hops[source] = 0;
    int found = 0;
    
    while (!queue.isEmpty()) {
        int u = queue.dequeue();
        if (hops[u] > 0 && hops[u] <= maxHops) {
            found++;
            if (print) cout << "    " << airspaceGraph.getSectorName(u) << " (" << hops[u] << " hop" << (hops[u] > 1 ? "s" : "") << ")\n";
        }
       
        if (hops[u] == maxHops) continue;             // don't look any further out
        
        for (const AdjNode* e = airspaceGraph.neighbors(u); e != nullptr; e = e->next)
            if (e->enabled && hops[e->to] == -1) { hops[e->to] = hops[u] + 1; queue.enqueue(e->to); }
    }
    return found;
}
//using BFS
bool RadarSweep::searchMissingFlight(int lastKnown) const {
    int n = airspaceGraph.getSectorCount();
    
    int tower = airspaceGraph.findSector("Control Tower");
    if (tower < 0 || lastKnown < 0 || lastKnown >= n) return false;
    
    bool visited[MAX_SECTORS];
    memset(visited, 0, sizeof(visited));
    
    int cameFrom[MAX_SECTORS];
    for (int i = 0; i < n; i++) cameFrom[i] = -1;
    IntQueue queue;
    queue.enqueue(tower);
    
    visited[tower] = true;
    bool found = false;
    while (!queue.isEmpty() && !found) {
        int u = queue.dequeue();
        
        if (u == lastKnown) { found = true; break; }
        for (const AdjNode* e = airspaceGraph.neighbors(u); e != nullptr; e = e->next)
            if (e->enabled && !visited[e->to]) { visited[e->to] = true; cameFrom[e->to] = u; queue.enqueue(e->to); }
    }
    if (!found) {
        cout << "  BFS finished: no corridor path from Control Tower to " << airspaceGraph.getSectorName(lastKnown) << ".\n";
        return false;
    }
    int path[MAX_SECTORS], length = 0;                // walk back from the target to the tower
    for (int v = lastKnown; v != -1; v = cameFrom[v]) path[length++] = v;
    cout << "  Search path: ";
    for (int i = length - 1; i >= 0; i--) cout << airspaceGraph.getSectorName(path[i]) << (i ? " -> " : "\n");
    return true;
}
