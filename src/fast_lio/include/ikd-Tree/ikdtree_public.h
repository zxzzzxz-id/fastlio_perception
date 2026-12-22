#define private public
#include "ikd_Tree.h"
#undef private

template<typename PointType>
class KD_TREE_PUBLIC : public KD_TREE<PointType>
{
    public:
        using Ptr = std::shared_ptr<KD_TREE_PUBLIC<PointType>>;

        // Called by the mapping thread between scans. A pending rebuild can
        // point inside the tree, and a running rebuild holds this lock.
        void clear_for_relocalization()
        {
            pthread_mutex_lock(&this->rebuild_ptr_mutex_lock);
            this->Rebuild_Ptr = nullptr;
            this->delete_tree_nodes(&this->Root_Node);
            if (this->STATIC_ROOT_NODE) {
                this->STATIC_ROOT_NODE->left_son_ptr = nullptr;
                this->delete_tree_nodes(&this->STATIC_ROOT_NODE);
            }
            pthread_mutex_unlock(&this->rebuild_ptr_mutex_lock);
        }

        int Add_Point(const PointType& point)
        {
            typename KD_TREE<PointType>::PointVector points;
            points.push_back(point);
            return this->Add_Points(points, false);
        }
};
