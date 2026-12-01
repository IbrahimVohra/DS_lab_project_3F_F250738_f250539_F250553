#include "Student2.h"



BSTNode* BSTflight::insertNode(BSTNode* node, Flight* f, bool& inserted) {
    if (node == nullptr) {                            // found the empty spot
        inserted = true;
        return new BSTNode{ f->callsign, f, nullptr, nullptr };
    }
    if (f->callsign < node->key) node->left = insertNode(node->left, f, inserted);
    else if (f->callsign > node->key) node->right = insertNode(node->right, f, inserted);
    else inserted = false;                            // same callsign twice: ignore
    return node;
}

bool BSTflight::insert(Flight* f) {
    if (f == nullptr) return false;
    bool inserted = false;
    root_ = insertNode(root_, f, inserted);
    if (inserted) count_++;
    return inserted;
}

Flight* BSTflight::search(const string& callsign) const {
    const BSTNode* current = root_;
    while (current != nullptr) {                      // go left or right until we find it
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
        BSTNode* successor = node->right;             // two children: use the next callsign in order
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
    root_ = removeNode(root_, callsign, removed);
    if (removed) count_--;
    return removed;
}

void BSTflight::inorder(const BSTNode* node) const {          // left, me, right = alphabetical
    if (node == nullptr) return;
    inorder(node->left);
    cout << "  " << node->flight->callsign << " | " << node->flight->aircraftType << " | "
         << node->flight->currentSector << " | P" << node->flight->priorityLevel << "\n";
    inorder(node->right);
}

void BSTflight::inorderTraversal() const {
    if (root_ == nullptr) { cout << "  (manifest is empty)\n"; return; }
    inorder(root_);
}

void BSTflight::prefixWalk(const BSTNode* node, const string& prefix) const {
    if (node == nullptr) return;
    prefixWalk(node->left, prefix);
    if (node->key.find(prefix) == 0) cout << "  " << node->flight->callsign << " | " << node->flight->aircraftType << "\n";
    prefixWalk(node->right, prefix);
}

void BSTflight::displayByPrefix(const string& prefix) const { prefixWalk(root_, prefix); }

int BSTflight::heightOf(const BSTNode* node) const {
    if (node == nullptr) return 0;
    int l = heightOf(node->left), r = heightOf(node->right);
    return 1 + (l > r ? l : r);
}

void BSTflight::destroy(BSTNode* node) {              // delete the children first, then the node
    if (node == nullptr) return;
    destroy(node->left);
    destroy(node->right);
    delete node;
}

void BSTflight::destroyTree() { destroy(root_); root_ = nullptr; count_ = 0; }

void AVLflight::updateHeight(AVLNode* n) {
    int l = h(n->left), r = h(n->right);
    n->height = 1 + (l > r ? l : r);
}

// Left-left lean: the left child becomes the new top of this part of the tree
AVLNode* AVLflight::rotateRight(AVLNode* y) {
    AVLNode* x = y->left;
    y->left = x->right;
    x->right = y;
    updateHeight(y);                                  // y is lower now, so fix it first
    updateHeight(x);
    return x;
}

// Right-right lean: the mirror image of rotateRight
AVLNode* AVLflight::rotateLeft(AVLNode* x) {
    AVLNode* y = x->right;
    x->right = y->left;
    y->left = x;
    updateHeight(x);
    updateHeight(y);
    return y;
}

// Left-right lean: straighten the left child first, then rotate right
AVLNode* AVLflight::rotateLeftRight(AVLNode* n) {
    n->left = rotateLeft(n->left);
    return rotateRight(n);
}

// Right-left lean: straighten the right child first, then rotate left
AVLNode* AVLflight::rotateRightLeft(AVLNode* n) {
    n->right = rotateRight(n->right);
    return rotateLeft(n);
}

AVLNode* AVLflight::rebalance(AVLNode* n) {
    updateHeight(n);
    int balance = balanceFactor(n);
    if (balance > 1) {                                // too heavy on the left
        if (balanceFactor(n->left) >= 0) { rotLL_++; return rotateRight(n); }
        rotLR_++; return rotateLeftRight(n);
    }
    if (balance < -1) {                               // too heavy on the right
        if (balanceFactor(n->right) <= 0) { rotRR_++; return rotateLeft(n); }
        rotRL_++; return rotateRightLeft(n);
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
    root_ = insertNode(root_, f, inserted);
    if (inserted) count_++;
    return inserted;
}

Flight* AVLflight::search(const string& callsign) const {
    const AVLNode* current = root_;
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
    root_ = removeNode(root_, callsign, removed);
    if (removed) count_--;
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
    if (root_ == nullptr) { cout << "  (index is empty)\n"; return; }
    inorder(root_);
}

void AVLflight::prefixWalk(const AVLNode* n, const string& prefix) const {
    if (n == nullptr) return;
    prefixWalk(n->left, prefix);
    if (n->key.find(prefix) == 0) cout << "  " << n->flight->callsign << " | " << n->flight->aircraftType << "\n";
    prefixWalk(n->right, prefix);
}

void AVLflight::displayByPrefix(const string& prefix) const { prefixWalk(root_, prefix); }

void AVLflight::destroy(AVLNode* n) {
    if (n == nullptr) return;
    destroy(n->left);
    destroy(n->right);
    delete n;
}

void AVLflight::destroyTree() { destroy(root_); root_ = nullptr; count_ = 0; }

void AVLflight::displayRotationStats() const {
    cout << "AVL rotations -> LL(right): " << rotLL_ << "  RR(left): " << rotRR_
         << "  LR: " << rotLR_ << "  RL: " << rotRL_ << "\n";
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

    Flight* temp = new Flight[n];                     // throw-away flights, only for this demo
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
