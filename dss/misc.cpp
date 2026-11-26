//
// Created by chiheb on 13/07/25.
//
#include "misc.h"

namespace dss {
    std::vector<sync_product_t> buildMetaStatesNames(const std::vector<std::vector<firing_sync_t>> &l_scc) {
        std::vector<sync_product_t> res;
        const size_t modules {l_scc.size()};
        for (const auto &list: l_scc) {
            if (list.empty()) return res; // A module cannot fire: no synchronisation
        }
        std::vector<size_t> counters(modules, 0);
        while (true) {
            ArrayModel<std::string> source_name(modules), ms_name(modules);
            for (size_t i {}; i < modules; ++i) {
                source_name[i] = l_scc[i][counters[i]].source;
                ms_name[i] = l_scc[i][counters[i]].target;
            }
            res.emplace_back(std::move(source_name), std::move(ms_name), l_scc[0][counters[0]].reached);
            // Next combination (odometer, the last module turns first)
            size_t i {modules};
            while (i > 0) {
                --i;
                if (++counters[i] < l_scc[i].size()) break;
                counters[i] = 0;
                if (i == 0) return res;
            }
            if (modules == 0) return res;
        }
    }

    std::string arrayModelToStdString(const ArrayModel<std::string> &model, const std::string &delimiter) {
        std::string result;
        for (size_t i = 0; i < model.size(); ++i) {
            if (i) result += delimiter;
            result += model[i];
        }
        return result;
    }

    std::string vectorToStdString(const std::vector<std::string> &vec, const std::string &delimiter) {
        std::string result;
        for (size_t i = 0; i < vec.size(); ++i) {
            if (i) result += delimiter;
            result += vec[i];
        }
        return result;
    }

    ArrayModel<std::string> vectorStringToArrayModel(const std::vector<std::string> &vec) {
        ArrayModel<std::string> result(vec.size());
        for (size_t i = 0; i < vec.size(); ++i) result[i] = vec[i];
        return result;
    }
}
