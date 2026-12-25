#!/usr/bin/env bash
# Usage: bash models-suspension-getters.sh HEADER
# Prints C++ for the models-*.sh generators: getters_NAME(object, rows) adds one row of kind G (see
# models-suspension.h) for each getter without arguments that a suspension header of chrono_models declares, so that no
# getter of the class is left out. NAME is the file name of HEADER. A force functor is sampled at the rest length of the
# same element (getSpringForceFunctor at getSpringRestLength).
set -euo pipefail
header=${1:?Provide a suspension header}
echo "template <class S>"
echo "static void getters_$(basename "$header" .h)(S& x, modelsusp::Rows& rows) {"
echo "    modelsusp::Getters g{rows};"
grep -oE '\bget[A-Za-z]+\(\)' "$header" | sed 's/()//' | awk '!seen[$0]++' | while read -r name; do
    case $name in
        *ForceFunctor | *ForceCallback) echo "    g.force(\"$name\", x.$name(), x.${name%Force*}RestLength());" ;;
        *) echo "    g.get(\"$name\", x.$name());" ;;
    esac
done
echo "}"
