//
// Created by chiheb on 14/12/24.
//

#ifndef MISC_H
#define MISC_H
#include <string>
#include <vector>

#include <cstring>
#include <iostream>
#include <cstdint>
#include <set>
#include <algorithm>
#include <sstream>
#include <stack>
#include <map>
#include <memory>
#include <list>
#include <tuple>
#include <unordered_set>

#include "ArrayModel.h"
#include "MarkingArray.h"
#include "Marking.h"
#include "Node.h"
#include "Place.h"
#include "Transition.h"
#include "ManageTransitionFusionSet.h"
#include "LocalGraph.h"
#include "SCC.h"
#include "ArcSync.h"
#include "MetaState.h"
#include "PetriNet.h"
#include "BuildPetri.h"
#include "ModuleSS.h"
#include "NameUtils.h"

using namespace std;

namespace dss {
    // Firing of a sync transition seen from one module: SCC names of the source and of the reached marking.
    // source is "-" if the module does not take part in the synchronisation
    struct firing_sync_t {
        std::string source;
        std::string target;
        const Marking *reached {}; // Reached marking (master module only)
    };

    // A synchronisation of the product: (source product, name of the destination metastates, marking reached by the
    // master module)
    using sync_product_t = std::tuple<ArrayModel<std::string>, ArrayModel<std::string>, const Marking *>;

    // Cartesian product of the firings of the modules (l_scc[i]: firings of module i)
    std::vector<sync_product_t> buildMetaStatesNames(const std::vector<std::vector<firing_sync_t>> &l_scc);

    std::string arrayModelToStdString(const ArrayModel<std::string> &model, const std::string &delimiter = " ");

    std::string vectorToStdString(const std::vector<std::string> &vec, const std::string &delimiter = " ");

    ArrayModel<std::string> vectorStringToArrayModel(const std::vector<std::string> &vec);
}

#endif //MISC_H
