#pragma once
#include "Common.h"

struct BSTNode {
    string   key;               // the callsign
    Flight*  flight;
    BSTNode* left;
    BSTNode* right;
};

class BSTflight {
private:
    BSTNode* root_ = nullptr;
    int      count_ = 0;
    BSTNode* insertNode(BSTNode* node, Flight* f, bool& inserted);
    BSTNode* removeNode(BSTNode* node, const string& key, bool& removed);
    void     inorder(const BSTNode* node) const;
    void     prefixWalk(const BSTNode* node, const string& prefix) const;
    int      heightOf(const BSTNode* node) const;
    void     destroy(BSTNode* node);
    BSTflight(const BSTflight&) = delete;
    BSTflight& operator=(const BSTflight&) = delete;
public:
    BSTflight() {}
    ~BSTflight() { destroyTree(); }
    bool    insert(Flight* f);                       // false if the callsign is already there
    Flight* search(const string& callsign) const;
    bool    remove(const string& callsign);          // needed when a flight lands
    void    inorderTraversal() const;                // prints flights alphabetically
    void    displayByPrefix(const string& prefix) const;   // e.g. every callsign starting with "BB"
    int     height() const { return heightOf(root_); }
    int     size() const { return count_; }
    void    destroyTree();
};
