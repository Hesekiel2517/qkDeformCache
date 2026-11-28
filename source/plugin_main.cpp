// plugin_main.cpp -- qkDeformCache: server registration
//
// The meta tree is built in pre_init() of the root, which the SDK runs from
// its deferred initializer when Modo loads the module. The SDK's own
// common/initialize.cpp provides the (empty) initialize() entry point.

#include <lxsdk/lxu_meta.hpp>

namespace qkdc {
void setupItemMeta(CLxMeta& root);
void setupCommandMeta(CLxMeta& root);
void setupActionMeta(CLxMeta& root);
}

namespace {
class CRoot : public CLxMetaRoot {
public:
    bool pre_init() override {
        qkdc::setupItemMeta(*this);
        qkdc::setupCommandMeta(*this);
        qkdc::setupActionMeta(*this);
        return false;
    }
};
CRoot g_root;
} // namespace
