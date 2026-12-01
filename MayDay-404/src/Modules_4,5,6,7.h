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
struct AVLNode {
    string   key;
    Flight*  flight;
    AVLNode* left;
    AVLNode* right;
    int      height;            // height of the subtree starting here (a leaf is 1)
};

class AVLflight {
private:
    AVLNode* root_ = nullptr;
    int      count_ = 0;
    int      rotLL_ = 0, 
             rotRR_ = 0, rotLR_ = 0, rotRL_ = 0;    // counted for the demo

    int  h(const AVLNode* n) const { return n ? n->height : 0; }
    int  balanceFactor(const AVLNode* n) const { return n ? h(n->left) - h(n->right) : 0; }
    void updateHeight(AVLNode* n);

    // the four rotations (private helpers)
    AVLNode* rotateRight(AVLNode* y);       // fixes a left-left lean
    AVLNode* rotateLeft(AVLNode* x);        // fixes a right-right lean
    AVLNode* rotateLeftRight(AVLNode* n);   // fixes a left-right lean
    AVLNode* rotateRightLeft(AVLNode* n);   // fixes a right-left lean
    AVLNode* rebalance(AVLNode* n);

    AVLNode* insertNode(AVLNode* n, Flight* f, bool& inserted);
    AVLNode* removeNode(AVLNode* n, const string& key, bool& removed);
    void     inorder(const AVLNode* n) const;
    void     prefixWalk(const AVLNode* n, const string& prefix) const;
    void     destroy(AVLNode* n);
    AVLflight(const AVLflight&) = delete;
    AVLflight& operator=(const AVLflight&) = delete;
public:
    AVLflight() {}
    ~AVLflight() { destroyTree(); }
    bool    insert(Flight* f);
    Flight* search(const string& callsign) const;
    bool    remove(const string& callsign);
    void    inorderTraversal() const;
    void    displayByPrefix(const string& prefix) const;
    int     height() const { return h(root_); }
    int     size() const { return count_; }
    void    destroyTree();
    void    displayRotationStats() const;
    int     totalRotations() const { return rotLL_ + rotRR_ + rotLR_ + rotRL_; }
};
