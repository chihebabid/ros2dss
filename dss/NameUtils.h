#ifndef DSS_NAMEUTILS_H
#define DSS_NAMEUTILS_H

#include <string>
#include <vector>
#include "ArrayModel.h"

namespace dss {
    // Key of a metastate name (product of SCC names) in hashed containers. SCC names never contain '\x1f'
    inline std::string nameKey(const ArrayModel<std::string> &name) {
        std::string key;
        for (size_t i {}; i < name.size(); ++i) {
            if (i) key.push_back('\x1f');
            key += name[i];
        }
        return key;
    }

    inline std::string nameKey(const std::vector<std::string> &name) {
        std::string key;
        for (size_t i {}; i < name.size(); ++i) {
            if (i) key.push_back('\x1f');
            key += name[i];
        }
        return key;
    }
}

#endif // DSS_NAMEUTILS_H
