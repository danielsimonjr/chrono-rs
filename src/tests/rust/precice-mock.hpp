// In-memory precice::Participant replaying a scripted coupling partner, shared by
// the generators precice-adapter.sh and precice-mbs.sh (see their headers).
#pragma once
#include <cmath>
#include <map>
#include <ostream>
#include <string>
#include <string_view>
#include <vector>
namespace mock {
struct Script {
    double window = 0.1, end = 0.3;
    int iterations = 1;
    bool initial_data = false;
    int id = 0;
    std::ostream* csv = nullptr;
    // Whether the partner asks for mesh edges (event 17: mesh, vertex ids), and the factor of the read values.
    bool connectivity = false;
    double scale = 1;
};
inline Script script;
inline int code(const std::string& s) {
    static const std::map<std::string, int> codes = {
        {"SolidMesh", 1}, {"SolidPlane", 2}, {"SolidAddedMass1", 3}, {"SolidAddedMass2", 4}, {"FluidAddedMass", 5},
        {"FluidMesh", 6}, {"Force", 1}, {"Displacement", 2}, {"Pressure", 3}, {"Flux", 4}, {"am1", 5}, {"am2", 6},
        // Multibody meshes and data; a 2D suffix marks the data of 2D meshes.
        {"BodyRefs", 7}, {"BodyPoints", 8}, {"PlaneRefs", 9}, {"PlanePoints", 10}, {"Torque", 7}, {"Position", 8},
        {"Rotation", 9}, {"Velocity", 10}, {"AngularVelocity", 11}, {"Acceleration", 12}, {"AngularAcceleration", 13},
        {"Force2D", 14}, {"Torque2D", 15}, {"Position2D", 16}, {"Rotation2D", 17}, {"Displacement2D", 18},
        {"Velocity2D", 19}, {"AngularVelocity2D", 20}, {"Acceleration2D", 21}, {"AngularAcceleration2D", 22}};
    return codes.at(s);
}
inline void row(int event, const std::vector<double>& values) {
    *script.csv << script.id << ',' << event;
    for (double v : values)
        *script.csv << ',' << v;
    *script.csv << '\n';
}
}  // namespace mock
namespace precice {
class Participant {
  public:
    Participant(std::string_view, std::string_view, int, int) : m_write(mock::script.iterations > 1) {}
    int getMeshDimensions(std::string_view mesh) const {
        std::string m(mesh);
        return (m == "SolidPlane" || m == "PlaneRefs" || m == "PlanePoints") ? 2 : 3;
    }
    int getDataDimensions(std::string_view, std::string_view data) const {
        std::string d(data);
        static const std::map<std::string, int> dims = {
            {"Force", 3},        {"Displacement", 3},    {"Torque", 3},          {"Position", 3},
            {"Rotation", 3},     {"Velocity", 3},        {"AngularVelocity", 3}, {"Acceleration", 3},
            {"AngularAcceleration", 3}, {"Force2D", 2}, {"Position2D", 2},  {"Displacement2D", 2},
            {"Velocity2D", 2},   {"Acceleration2D", 2}};
        auto it = dims.find(d);
        return it == dims.end() ? 1 : it->second;
    }
    void setMeshVertices(std::string_view mesh, const std::vector<double>& positions, std::vector<int>& ids) {
        std::string m(mesh);
        int dim = getMeshDimensions(mesh);
        std::vector<double> values = {double(mock::code(m)), double(positions.size() / dim)};
        for (size_t i = 0; i < ids.size(); i++)
            ids[i] = m_next[m]++;
        values.insert(values.end(), positions.begin(), positions.end());
        mock::row(15, values);
    }
    bool requiresInitialData() { return mock::script.initial_data; }
    void initialize() { mock::row(11, {}); }
    double getMaxTimeStepSize() const { return mock::script.window - m_offset; }
    bool isCouplingOngoing() const { return m_ongoing; }
    bool isTimeWindowComplete() const { return m_complete; }
    bool requiresWritingCheckpoint() {
        bool r = m_write;
        m_write = false;
        return r;
    }
    bool requiresReadingCheckpoint() {
        bool r = m_read;
        m_read = false;
        return r;
    }
    void advance(double dt) {
        mock::row(12, {dt});
        const auto& s = mock::script;
        m_offset += dt;
        m_complete = false;
        if (m_offset >= s.window - 1e-12) {
            m_offset = 0;
            if (m_pass + 1 < s.iterations) {
                m_pass++;
                m_read = true;
            } else {
                m_pass = 0;
                m_window++;
                m_complete = true;
                m_write = s.iterations > 1;
                m_ongoing = m_window * s.window < s.end - 1e-12;
            }
        }
    }
    void writeData(std::string_view mesh, std::string_view data, const std::vector<int>& ids,
                   const std::vector<double>& values) {
        std::vector<double> v = {double(mock::code(std::string(mesh))), double(mock::code(std::string(data))),
                                 double(ids.size())};
        v.insert(v.end(), values.begin(), values.end());
        mock::row(14, v);
    }
    void readData(std::string_view mesh, std::string_view data, const std::vector<int>& ids, double rel,
                  std::vector<double>& values) {
        int m = mock::code(std::string(mesh)), d = mock::code(std::string(data));
        size_t dim = values.size() / std::max<size_t>(ids.size(), 1);
        for (size_t i = 0; i < ids.size(); i++)
            for (size_t c = 0; c < dim; c++)
                values[i * dim + c] = mock::script.scale * (1000.0 * m_window + 100.0 * m_pass + 10.0 * ids[i] + c +
                                      0.5 * (m_offset + rel) + 0.01 * m + 0.001 * d);
        std::vector<double> v = {double(m), double(d), rel};
        v.insert(v.end(), values.begin(), values.end());
        mock::row(13, v);
    }
    void finalize() { mock::row(16, {}); }
    bool requiresMeshConnectivityFor(std::string_view) const { return mock::script.connectivity; }
    void setMeshEdges(std::string_view mesh, const std::vector<int>& ids) {
        std::vector<double> v = {double(mock::code(std::string(mesh)))};
        v.insert(v.end(), ids.begin(), ids.end());
        mock::row(17, v);
    }

  private:
    double m_offset = 0;
    int m_window = 0, m_pass = 0;
    bool m_write, m_read = false, m_complete = false, m_ongoing = true;
    std::map<std::string, int> m_next;
};
}  // namespace precice
