// Description builder shared by the models-*.sh generators. A Doc holds the
// rows of one class: key path ('|' between object levels), kind (s string,
// n number, v numeric array, t two-column table flattened row by row, b boolean)
// and value. A key that ends in [] holds an array with one object.
// tsv() writes the rows of rust/src/vehicle_models/*.tsv; json() writes the same
// description as nested JSON for the C++ template readers.
#pragma once

#include <algorithm>
#include <cstdio>
#include <ostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "chrono/core/ChVector3.h"

namespace modeldoc {
using chrono::ChVector3d;

inline std::string num(double x) {
    char b[32];
    std::snprintf(b, sizeof b, "%.17g", x);
    return b;
}

// One description: ordered rows of key path, kind and value text.
struct Doc {
    std::string vehicle, name;
    struct Row {
        std::vector<std::string> path;
        char kind;
        std::vector<double> v;
        std::string s;
    };
    std::vector<Row> rows;
    static std::vector<std::string> split(const std::string& p) {
        std::vector<std::string> parts;
        std::stringstream in(p);
        for (std::string s; std::getline(in, s, '|');)
            parts.push_back(s);
        return parts;
    }
    void s(const std::string& p, const std::string& x) { rows.push_back({split(p), 's', {}, x}); }
    void n(const std::string& p, double x) { rows.push_back({split(p), 'n', {x}, ""}); }
    void b(const std::string& p, bool x) { rows.push_back({split(p), 'b', {}, x ? "true" : "false"}); }
    void v(const std::string& p, std::vector<double> x) { rows.push_back({split(p), 'v', x, ""}); }
    void v3(const std::string& p, const ChVector3d& x) { v(p, {x.x(), x.y(), x.z()}); }
    void t(const std::string& p, const std::vector<std::pair<double, double>>& x) {
        std::vector<double> flat;
        for (auto& q : x) {
            flat.push_back(q.first);
            flat.push_back(q.second);
        }
        rows.push_back({split(p), 't', flat, ""});
    }
    void tsv(std::ostream& o) const {
        for (auto& r : rows) {
            o << vehicle << '\t' << name << '\t';
            for (size_t i = 0; i < r.path.size(); i++)
                o << (i ? "|" : "") << r.path[i];
            o << '\t' << r.kind << '\t';
            if (r.kind == 's' || r.kind == 'b')
                o << r.s;
            for (size_t i = 0; i < r.v.size(); i++)
                o << (i ? "," : "") << num(r.v[i]);
            o << '\n';
        }
    }
    // Nested JSON with objects in the order of their first key.
    std::string json() const { return object(0, 0, rows.size()); }
    std::string value(const Row& r) const {
        switch (r.kind) {
            case 's':
                return '"' + r.s + '"';
            case 'b':
                return r.s;
            case 'n':
                return num(r.v[0]);
            case 'v': {
                std::string s = "[";
                for (size_t i = 0; i < r.v.size(); i++)
                    s += (i ? "," : "") + num(r.v[i]);
                return s + "]";
            }
            default: {
                std::string s = "[";
                for (size_t i = 0; i < r.v.size(); i += 2)
                    s += (i ? ",[" : "[") + num(r.v[i]) + "," + num(r.v[i + 1]) + "]";
                return s + "]";
            }
        }
    }
    std::string object(size_t depth, size_t first, size_t last) const {
        std::string s = "{";
        std::vector<std::string> done;
        for (size_t i = first; i < last; i++) {
            const auto& key = rows[i].path[depth];
            if (std::find(done.begin(), done.end(), key) != done.end())
                continue;
            done.push_back(key);
            const bool array = key.size() > 2 && key.compare(key.size() - 2, 2, "[]") == 0;
            s += (done.size() > 1 ? "," : "") + ('"' + (array ? key.substr(0, key.size() - 2) : key) + "\":");
            if (rows[i].path.size() == depth + 1) {
                s += value(rows[i]);
                continue;
            }
            // Rows of one object are contiguous by construction.
            size_t j = i;
            while (j < last && rows[j].path.size() > depth + 1 && rows[j].path[depth] == key)
                j++;
            s += array ? "[" + object(depth + 1, i, j) + "]" : object(depth + 1, i, j);
        }
        return s + "}";
    }
};

inline void header(Doc& d,
                   const std::string& vehicle,
                   const std::string& name,
                   const std::string& type,
                   const std::string& templ) {
    d.vehicle = vehicle;
    d.name = name;
    d.s("Name", name);
    d.s("Type", type);
    d.s("Template", templ);
}
}  // namespace modeldoc
