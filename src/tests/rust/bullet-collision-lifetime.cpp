// LeakSanitizer regression for the lifetime of Bullet collision dispatch factories.
// Two separate systems exercise the same allocation pattern as a tracked and a
// wheeled MBS node, without involving MPI or any vehicle subsystems.
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"

int main() {
    for (int i = 0; i < 2; ++i) {
        chrono::ChCollisionSystemBullet collision;
    }
}
