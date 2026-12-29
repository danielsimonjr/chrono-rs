// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================

#include <algorithm>

#include "chrono/core/ChClassFactory.h"

namespace chrono {

// Created before the first registration finishes construction. The factory
// remains available when empty and is destroyed after the registrations.
ChClassFactory* ChClassFactory::GetGlobalClassFactory() {
    static ChClassFactory factory;
    return &factory;
}

void ChClassFactory::ClassRegister(const std::string& keyName, ChClassRegistrationBase* registration) {
    GetGlobalClassFactory()->_ClassRegister(keyName, registration);
}

void ChClassFactory::ClassUnregister(const std::string& keyName) {
    GetGlobalClassFactory()->_ClassUnregister(keyName);
}

void ChClassFactory::_ClassRegister(const std::string& keyName, ChClassRegistrationBase* registration) {
    const auto type = registration->get_type_index();
    const auto current = class_map.find(keyName);
    if (current != class_map.end() && current->second != registration) {
        if (current->second->get_type_index() == type)
            shadowed[keyName].push_back(current->second);
        else
            _ClassUnregister(keyName);
    }
    class_map[keyName] = registration;
    class_map_typeids[type] = registration;
}

void ChClassFactory::_ClassUnregister(const std::string& keyName, ChClassRegistrationBase* owner) {
    auto named = class_map.find(keyName);
    if (!owner && named == class_map.end())
        return;
    auto* removed = owner ? owner : named->second;
    const auto type = removed->get_type_index();

    // Explicit removal withdraws the entire tag. Destruction withdraws a
    // single owner, including aliases and any shadowed copies of that owner.
    if (!owner) {
        shadowed.erase(keyName);
        class_map.erase(named);
    } else {
        for (auto it = shadowed.begin(); it != shadowed.end();) {
            auto& stack = it->second;
            stack.erase(std::remove(stack.begin(), stack.end(), owner), stack.end());
            auto& active = class_map.at(it->first);
            if (active == owner && !stack.empty()) {
                active = stack.back();
                stack.pop_back();
            }
            if (stack.empty())
                it = shadowed.erase(it);
            else
                ++it;
        }
        for (auto it = class_map.begin(); it != class_map.end();) {
            if (it->second == owner)
                it = class_map.erase(it);
            else
                ++it;
        }
    }

    // Keep a newer type binding. If its owner disappeared, select a
    // surviving name deterministically, as the portable registry does.
    auto binding = class_map_typeids.find(type);
    if (binding == class_map_typeids.end() || binding->second != removed)
        return;
    auto next = class_map.end();
    for (auto it = class_map.begin(); it != class_map.end(); ++it) {
        if (it->second->get_type_index() == type && (next == class_map.end() || it->first < next->first))
            next = it;
    }
    if (next == class_map.end())
        class_map_typeids.erase(binding);
    else
        binding->second = next->second;
}

/////////////// ChCastingMap ///////////////
ChCastingMap::ChCastingMap(const std::string& from,
                           const std::type_index& from_ti,
                           const std::string& to,
                           const std::type_index& to_ti,
                           std::function<void*(void*)> conv_ptr_fun,
                           std::function<std::shared_ptr<void>(std::shared_ptr<void>)> conv_shptr_fun) {
    ChCastingMap::AddCastingFunction(from, from_ti, to, to_ti, conv_ptr_fun, conv_shptr_fun);
}

ChCastingMap::conv_map_type& ChCastingMap::getCastingMap() {
    static ChCastingMap::conv_map_type casting_map;
    return casting_map;
}

ChCastingMap::ti_map_type& ChCastingMap::getTypeIndexMap() {
    static ChCastingMap::ti_map_type typeindex_map;
    return typeindex_map;
}

std::string ChCastingMap::GetClassnameFromPtrTypeindex(std::type_index typeindex) {
    return ChCastingMap::getTypeIndexMap()[typeindex];
}

void* ChCastingMap::Convert(const std::string& from, const std::string& to, void* vptr) {
    if (from.compare(to) == 0)
        return vptr;

    bool success = true;
    return ChCastingMap::_convert(from, to, vptr, success);
}

void* ChCastingMap::Convert(const std::string& from, const std::type_index& to_ti, void* vptr) {
    std::string to = ChCastingMap::GetClassnameFromPtrTypeindex(to_ti);
    if (to.compare("") == 0 || from.compare(to) == 0)
        return vptr;

    bool success = true;
    return ChCastingMap::_convert(from, to, vptr, success);
}

void* ChCastingMap::Convert(const std::type_index& from_ti, const std::string& to, void* vptr) {
    std::string from = ChCastingMap::GetClassnameFromPtrTypeindex(from_ti);
    if (from.compare("") == 0 || from.compare(to) == 0)
        return vptr;

    bool success = true;
    return ChCastingMap::_convert(from, to, vptr, success);
}

void* ChCastingMap::Convert(const std::type_index& from_ti, const std::type_index& to_ti, void* vptr) {
    std::string from = ChCastingMap::GetClassnameFromPtrTypeindex(from_ti);
    std::string to = ChCastingMap::GetClassnameFromPtrTypeindex(to_ti);
    if (from.compare("") == 0 || to.compare("") == 0 || from.compare(to) == 0)
        return vptr;

    bool success = true;
    return ChCastingMap::_convert(from, to, vptr, success);
}

std::shared_ptr<void> ChCastingMap::Convert(const std::string& from,
                                            const std::string& to,
                                            std::shared_ptr<void> vptr) {
    if (from.compare(to) == 0)
        return vptr;
    bool success = true;
    return ChCastingMap::_convert(from, to, vptr, success);
}

std::shared_ptr<void> ChCastingMap::Convert(const std::string& from,
                                            const std::type_index& to_ti,
                                            std::shared_ptr<void> vptr) {
    std::string to = ChCastingMap::GetClassnameFromPtrTypeindex(to_ti);
    if (to.compare("") == 0 || from.compare(to) == 0)
        return vptr;

    bool success = true;
    return ChCastingMap::_convert(from, to, vptr, success);
}

std::shared_ptr<void> ChCastingMap::Convert(const std::type_index& from_ti,
                                            const std::string& to,
                                            std::shared_ptr<void> vptr) {
    std::string from = ChCastingMap::GetClassnameFromPtrTypeindex(from_ti);
    if (from.compare("") == 0 || from.compare(to) == 0)
        return vptr;

    bool success = true;
    return ChCastingMap::_convert(from, to, vptr, success);
}

std::shared_ptr<void> ChCastingMap::Convert(const std::type_index& from_ti,
                                            const std::type_index& to_ti,
                                            std::shared_ptr<void> vptr) {
    std::string from = ChCastingMap::GetClassnameFromPtrTypeindex(from_ti);
    std::string to = ChCastingMap::GetClassnameFromPtrTypeindex(to_ti);
    if (from.compare("") == 0 || to.compare("") == 0 || from.compare(to) == 0)
        return vptr;

    bool success = true;
    return ChCastingMap::_convert(from, to, vptr, success);
}

void* ChCastingMap::_convert(const std::string& from, const std::string& to, void* vptr, bool& success) {
    ChCastingMap::conv_map_type& casting_map = ChCastingMap::getCastingMap();

    // look for a direct conversion from 'from' to 'to'
    ChCastingMap::conv_map_type::iterator conv_it = casting_map.find(std::make_pair(from, to));
    if (conv_it != casting_map.end()) {
        success = true;
        return conv_it->second.first(vptr);
    } else {
        // since a *direct* conversion does not exist, it might be that a multi-step conversion is viable:
        // from --> intermediate --> to
        // look for a conversion from 'from' to 'intermediate'; if exists, convert from 'intermediate' to 'to'
        for (ChCastingMap::conv_map_type::iterator from_it = casting_map.begin(); from_it != casting_map.end();
             ++from_it) {
            if (from_it->first.first.compare(from) == 0) {
                bool from_intermediate_success = false;
                std::string intermediate = from_it->first.second;
                // convert from 'from' to 'intermediate': it should be trivial
                void* intermediate_ptr = ChCastingMap::_convert(from, intermediate, vptr, from_intermediate_success);
                assert(
                    from_intermediate_success &&
                    "Developer error: the conversion was expected to successfully execute but something went wrong.");
                // the intermediate_ptr is now of type intermediate; let's see if it can cast from 'intermediate' to
                // 'to'
                void* to_vptr = ChCastingMap::_convert(intermediate, to, intermediate_ptr, success);
                if (success) {
                    return to_vptr;
                }
            }
        }
    }

    success = false;
    return vptr;
}

// TODO: DARIOM this function is completely identical to the other _conver except for:
// - 'void*' replaced by 'std::shared_ptr<void>'
// - 'return conv_it->second.first(vptr)' replaced by 'return conv_it->second.second(vptr)'
std::shared_ptr<void> ChCastingMap::_convert(const std::string& from,
                                             const std::string& to,
                                             std::shared_ptr<void> vptr,
                                             bool& success) {
    ChCastingMap::conv_map_type& casting_map = ChCastingMap::getCastingMap();

    // look for a direct conversion from 'from' to 'to'
    ChCastingMap::conv_map_type::iterator conv_it = casting_map.find(std::make_pair(from, to));
    if (conv_it != casting_map.end()) {
        success = true;
        return conv_it->second.second(vptr);
    } else {
        // since a *direct* conversion does not exist, it might be that a multi-step conversion is viable:
        // from --> intermediate --> to
        // look for a conversion from 'from' to 'intermediate'; if exists, convert from 'intermediate' to 'to'
        for (ChCastingMap::conv_map_type::iterator from_it = casting_map.begin(); from_it != casting_map.end();
             ++from_it) {
            if (from_it->first.first.compare(from) == 0) {
                bool from_intermediate_success = false;
                std::string intermediate = from_it->first.second;
                // convert from 'from' to 'intermediate': it should be trivial
                std::shared_ptr<void> intermediate_ptr =
                    ChCastingMap::_convert(from, intermediate, vptr, from_intermediate_success);
                assert(
                    from_intermediate_success &&
                    "Developer error: the conversion was expected to successfully execute but something went wrong.");
                // the intermediate_ptr is now of type intermediate; let's see if it can cast from 'intermediate' to
                // 'to'
                std::shared_ptr<void> to_vptr = ChCastingMap::_convert(intermediate, to, intermediate_ptr, success);
                if (success) {
                    return to_vptr;
                }
            }
        }
    }

    success = false;
    return vptr;
}

void ChCastingMap::AddCastingFunction(const std::string& from,
                                      const std::type_index& from_ti,
                                      const std::string& to,
                                      const std::type_index& to_ti,
                                      std::function<void*(void*)> conv_ptr_fun,
                                      std::function<std::shared_ptr<void>(std::shared_ptr<void>)> conv_shptr_fun) {
    ChCastingMap::getCastingMap()[std::make_pair(from, to)] = std::make_pair(conv_ptr_fun, conv_shptr_fun);
    ChCastingMap::getTypeIndexMap()[from_ti] = from;
    ChCastingMap::getTypeIndexMap()[to_ti] = to;
}

void ChCastingMap::PrintCastingFunctions() {
    for (const auto& element_from : ChCastingMap::getCastingMap()) {
        std::cout << element_from.first.first << " -> " << element_from.first.second << std::endl;
    }
}

}  // end namespace chrono
