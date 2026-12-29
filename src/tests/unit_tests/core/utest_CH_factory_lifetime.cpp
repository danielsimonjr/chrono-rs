// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution.
// =============================================================================
#include <memory>
#include "gtest/gtest.h"
#include "chrono/core/ChClassFactory.h"

using namespace chrono;

namespace {
struct First {};
struct Second {};
using Registration = ChClassRegistration<First>;
using Factory = ChClassFactory;

TEST(FactoryLifetime, DuplicateOwnersInEitherOrder) {
    auto first = std::make_unique<Registration>("ScopedOwner");
    {
        Registration second("ScopedOwner");
        EXPECT_EQ(Factory::GetClass("ScopedOwner"), &second);
        EXPECT_EQ(Factory::GetClassTagName(typeid(First)), "ScopedOwner");
    }
    EXPECT_EQ(Factory::GetClass("ScopedOwner"), first.get());
    auto third = std::make_unique<Registration>("ScopedOwner");
    first.reset();
    EXPECT_EQ(Factory::GetClass("ScopedOwner"), third.get());
    EXPECT_EQ(Factory::GetClassTagName(typeid(First)), "ScopedOwner");
    third.reset();
    EXPECT_FALSE(Factory::IsClassRegistered("ScopedOwner"));
    EXPECT_FALSE(Factory::IsClassRegistered(typeid(First)));
}

TEST(FactoryLifetime, ExplicitWithdrawalAndReuse) {
    Factory::ClassUnregister("ScopedOwner");
    {
        Registration first("ScopedOwner");
        Factory::ClassUnregister("ScopedOwner");
        Factory::ClassUnregister("ScopedOwner");
        EXPECT_FALSE(Factory::IsClassRegistered("ScopedOwner"));
        EXPECT_FALSE(Factory::IsClassRegistered(typeid(First)));
    }
    Registration next("ScopedOwner");
    EXPECT_EQ(Factory::GetClass("ScopedOwner"), &next);
    EXPECT_EQ(Factory::GetClassTagName(typeid(First)), "ScopedOwner");
}

TEST(FactoryLifetime, AliasesAndRebinding) {
    auto first = std::make_unique<Registration>("ScopedOwner");
    Factory::ClassRegister("Alias", first.get());
    Factory::ClassUnregister("Alias");
    EXPECT_EQ(Factory::GetClassTagName(typeid(First)), "ScopedOwner");
    Factory::ClassRegister("Alias", first.get());
    ChClassRegistration<Second> second("ScopedOwner");
    EXPECT_EQ(Factory::GetClass("Alias"), first.get());
    first.reset();
    EXPECT_FALSE(Factory::IsClassRegistered("Alias"));
    EXPECT_FALSE(Factory::IsClassRegistered(typeid(First)));
    EXPECT_EQ(Factory::GetClass("ScopedOwner"), &second);
    EXPECT_EQ(Factory::GetClassTagName(typeid(Second)), "ScopedOwner");
}
}  // namespace
