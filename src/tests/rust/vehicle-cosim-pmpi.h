// PMPI recorder shared by the vehicle co-simulation generators (vehicle-cosim.sh,
// vehicle-cosim-rover.sh): compile it into the MPI program; trace_open writes
// one file per rank, PATH.RANK, with the M rows those scripts describe.
// Interposed MPI calls: log, then forward to the PMPI entry points.
#include <mpi.h>
#include <cstdio>
#include <cstdlib>
#include <string>
static FILE* trace = nullptr;
static long seq = 0;
static int me = -1;
static int code(MPI_Datatype t) {
    if (t == MPI_INT) return 0;
    if (t == MPI_FLOAT) return 1;
    if (t == MPI_DOUBLE) return 2;
    if (t == MPI_CHAR) return 3;
    std::abort();
}
static void values(const void* buf, int count, int dt) {
    for (int i = 0; i < count; i++) {
        switch (dt) {
            case 0: std::fprintf(trace, ",%d", ((const int*)buf)[i]); break;
            case 1: std::fprintf(trace, ",%.9g", (double)((const float*)buf)[i]); break;
            case 2: std::fprintf(trace, ",%.17g", ((const double*)buf)[i]); break;
            case 3: std::fprintf(trace, ",%d", (int)((const unsigned char*)buf)[i]); break;
        }
    }
    std::fprintf(trace, "\n");
}
void trace_open(const std::string& path) {
    PMPI_Comm_rank(MPI_COMM_WORLD, &me);
    trace = std::fopen((path + "." + std::to_string(me)).c_str(), "w");
}
void trace_close() { std::fclose(trace); }
FILE* trace_file() { return trace; }
extern "C" {
int MPI_Send(const void* buf, int count, MPI_Datatype t, int dest, int tag, MPI_Comm comm) {
    int dt = code(t);
    std::fprintf(trace, "M,%d,%ld,0,%d,%d,%d,%d", me, seq++, dest, tag, dt, count);
    values(buf, count, dt);
    return PMPI_Send(buf, count, t, dest, tag, comm);
}
int MPI_Recv(void* buf, int count, MPI_Datatype t, int source, int tag, MPI_Comm comm, MPI_Status* status) {
    MPI_Status s;
    int rc = PMPI_Recv(buf, count, t, source, tag, comm, &s);
    int n = 0;
    PMPI_Get_count(&s, t, &n);
    int dt = code(t);
    std::fprintf(trace, "M,%d,%ld,1,%d,%d,%d,%d", me, seq++, s.MPI_SOURCE, s.MPI_TAG, dt, n);
    values(buf, n, dt);
    if (status != MPI_STATUS_IGNORE) *status = s;
    return rc;
}
int MPI_Allgather(const void* sb, int sc, MPI_Datatype st, void* rb, int rc, MPI_Datatype rt, MPI_Comm comm) {
    int r = PMPI_Allgather(sb, sc, st, rb, rc, rt, comm);
    int size = 0;
    PMPI_Comm_size(comm, &size);
    std::fprintf(trace, "M,%d,%ld,2,-1,-1,0,%d,%d", me, seq++, size, *(const int*)sb);
    values(rb, size * rc, code(rt));
    return r;
}
}
