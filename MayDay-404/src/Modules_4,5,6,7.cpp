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

