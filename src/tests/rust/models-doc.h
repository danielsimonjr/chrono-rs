// Description builder shared by the models-*.sh generators. A Doc holds the
// rows of one class: key path ('|' between object levels), kind (s string,
// n number, v numeric array, t two-column table flattened row by row, b boolean)
// and value. A key that ends in [] holds an array with one object; keys
// name[0], name[1], ... in order hold the objects of one array. A row of kind
// N, V, T (compiled()) or S (compiled_s()) holds the value that the compiled
// class gives where it contradicts its documentation; json() leaves it out.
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
    // The compiled value of the key p of kind n, v or t (numbers as v() takes them, t flattened).
    void compiled(const std::string& p, char kind, std::vector<double> x) {
        rows.push_back({split(p), char(kind - 'a' + 'A'), x, ""});
    }
    // The compiled value of the string key p.
    void compiled_s(const std::string& p, const std::string& x) { rows.push_back({split(p), 'S', {}, x}); }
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
            if (r.kind == 's' || r.kind == 'S' || r.kind == 'b')
                o << r.s;
            for (size_t i = 0; i < r.v.size(); i++)
                o << (i ? "," : "") << num(r.v[i]);
            o << '\n';
        }
    }
    // Nested JSON with objects in the order of their first key.
    std::string json() const {
        Doc d = *this;
        d.rows.erase(std::remove_if(d.rows.begin(), d.rows.end(), [](const Row& r) { return r.kind < 'a'; }), d.rows.end());
        return d.object(0, 0, d.rows.size());
    }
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
    // Element index of a key name[i] (i digits without a leading zero), or -1.
    static long element(const std::string& key, std::string& name) {
        const size_t open = key.rfind('[');
        if (key.empty() || key.back() != ']' || open == std::string::npos || open == 0 || open + 2 >= key.size())
            return -1;
        const std::string index = key.substr(open + 1, key.size() - open - 2);
        if (index.find_first_not_of("0123456789") != std::string::npos || (index.size() > 1 && index[0] == '0'))
            return -1;
        name = key.substr(0, open);
        return std::stol(index);
    }
    // The text of the value or object of rows[i..j) whose key at this depth starts at row i.
    std::string member(size_t depth, size_t i, size_t last, size_t& j) const {
        const auto& key = rows[i].path[depth];
        j = i + 1;
        if (rows[i].path.size() == depth + 1)
            return value(rows[i]);
        // Rows of one object are contiguous by construction.
        j = i;
        while (j < last && rows[j].path.size() > depth + 1 && rows[j].path[depth] == key)
            j++;
        return object(depth + 1, i, j);
    }
    std::string object(size_t depth, size_t first, size_t last) const {
        std::string s = "{";
        std::vector<std::string> done;
        for (size_t i = first; i < last; i++) {
            const auto& key = rows[i].path[depth];
            if (std::find(done.begin(), done.end(), key) != done.end())
                continue;
            done.push_back(key);
            std::string name;
            const long index = element(key, name);
            const bool array = index < 0 && key.size() > 2 && key.compare(key.size() - 2, 2, "[]") == 0;
            if (index < 0)
                name = array ? key.substr(0, key.size() - 2) : key;
            s += (done.size() > 1 ? "," : "") + ('"' + name + "\":");
            size_t j;
            if (index < 0) {
                const std::string text = member(depth, i, last, j);
                s += array ? "[" + text + "]" : text;
                continue;
            }
            // An array of objects: the groups name[0], name[1], ... in order.
            s += "[" + member(depth, i, last, j);
            for (long k = 1;; k++) {
                const std::string next = name + "[" + std::to_string(k) + "]";
                if (j >= last || rows[j].path[depth] != next)
                    break;
                done.push_back(next);
                s += "," + member(depth, j, last, j);
            }
            s += "]";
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
