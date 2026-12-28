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
// Authors: Alessandro Tasora, Radu Serban
// =============================================================================

#include "chrono/physics/ChLoad.h"

namespace chrono {

void ChLoadJacobians::SetVariables(std::vector<ChVariables*> mvariables) {
    KRM.SetVariables(mvariables);
    auto nscalar_coords = KRM.GetMatrix().cols();
    K.setZero(nscalar_coords, nscalar_coords);
    R.setZero(nscalar_coords, nscalar_coords);
    M.setZero(nscalar_coords, nscalar_coords);
}

// -----------------------------------------------------------------------------

ChLoadBase::ChLoadBase() : m_jacobians(nullptr) {}

ChLoadBase::~ChLoadBase() {
    delete m_jacobians;
}

void ChLoadBase::Update(double time, UpdateFlags update_flags) {
    UpdateLoad(time, update_flags, false);
}

void ChLoadBase::UpdateLoad(double time, UpdateFlags update_flags, bool commit_last) {
    ChObj::Update(time, update_flags);

    // current state speed & position
    ChState mstate_x(LoadGetNumCoordsPosLevel(), 0);
    LoadGetStateBlock_x(mstate_x);
    ChStateDelta mstate_w(LoadGetNumCoordsVelLevel(), 0);
    LoadGetStateBlock_w(mstate_w);

    // Analytic Jacobians can depend on cached forces. Preserve that order by
    // default. Plastic bushings must use the incoming history for all trials.
    if (!commit_last)
        ComputeQ(&mstate_x, &mstate_w);

    // compute the jacobian, at current state
    if (IsStiff()) {
        if (!m_jacobians)
            CreateJacobianMatrices();
        ComputeJacobian(&mstate_x, &mstate_w);
    }
    if (commit_last)
        ComputeQ(&mstate_x, &mstate_w);
}

void ChLoadBase::InjectKRMMatrices(ChSystemDescriptor& descriptor) {
    if (m_jacobians) {
        descriptor.InsertKRMBlock(&m_jacobians->KRM);
    }
}

void ChLoadBase::LoadKRMMatrices(double Kfactor, double Rfactor, double Mfactor) {
    if (m_jacobians) {
        m_jacobians->KRM.GetMatrix().setZero();
        m_jacobians->KRM.GetMatrix() += m_jacobians->K * Kfactor;
        m_jacobians->KRM.GetMatrix() += m_jacobians->R * Rfactor;
        m_jacobians->KRM.GetMatrix() += m_jacobians->M * Mfactor;
    }
}

// -----------------------------------------------------------------------------

namespace {

// The local force and mass matrices always contain every block. Only active
// blocks have usable global offsets. Use the same mapping in both directions.
template <class Visit>
void VisitRows(const std::shared_ptr<ChLoadable>& item, Visit visit, unsigned int& local) {
    for (unsigned int i = 0; i < item->GetNumSubBlocks(); ++i) {
        const auto size = item->GetSubBlockSize(i);
        if (item->IsSubBlockActive(i)) {
            const auto offset = item->GetSubBlockOffset(i);
            for (unsigned int j = 0; j < size; ++j)
                visit(local + j, offset + j);
        }
        local += size;
    }
}

template <class Visit>
void ActiveRows(const std::shared_ptr<ChLoadable>& item, Visit visit) {
    unsigned int local = 0;
    VisitRows(item, visit, local);
}

template <class Visit>
void ActiveRows(const std::vector<std::shared_ptr<ChLoadable>>& items, Visit visit) {
    unsigned int local = 0;
    for (const auto& item : items)
        VisitRows(item, visit, local);
}

template <class Items>
void AddForce(const Items& items, const ChVectorDynamic<>& q, ChVectorDynamic<>& r, double scale) {
    ActiveRows(items, [&](unsigned int i, unsigned int j) { r(j) += scale * q(i); });
}

template <class Items>
void AddMassProduct(const Items& items,
                    const ChMatrixDynamic<>& mass,
                    ChVectorDynamic<>& r,
                    const ChVectorDynamic<>& w,
                    double scale) {
    ChVectorDynamic<> local = ChVectorDynamic<>::Zero(mass.cols());
    ActiveRows(items, [&](unsigned int i, unsigned int j) { local(i) = w(j); });
    ChVectorDynamic<> product = scale * mass * local;
    ActiveRows(items, [&](unsigned int i, unsigned int j) { r(j) += product(i); });
}

template <class Items>
void AddLumpedMass(const Items& items, const ChMatrixDynamic<>& mass, ChVectorDynamic<>& md, double& err, double scale) {
    ActiveRows(items, [&](unsigned int i, unsigned int j) { md(j) += scale * mass(i, i); });
    err += mass.sum() - mass.diagonal().sum();
}

// Evaluate every column from the same state. Re-evaluate the base point last
// so the residual and diagnostics (e.g. bushing force) agree after the call.
void Differentiate(ChLoadBase& load, const ChVectorDynamic<>& q, ChState* x, ChStateDelta* w) {
    auto& jac = *load.GetJacobians();
    struct TrialScope {
        bool& flag;
        bool saved;
        explicit TrialScope(bool& flag) : flag(flag), saved(flag) { flag = true; }
        ~TrialScope() { flag = saved; }
    } trial(jac.evaluating);

    constexpr double step = 1e-8;
    const int n = load.LoadGetNumCoordsVelLevel();
    load.ComputeQ(x, w);
    const ChVectorDynamic<> base = q;
    ChState moved(load.LoadGetNumCoordsPosLevel(), nullptr);
    ChStateDelta delta(n, nullptr);
    delta.setZero(n, nullptr);
    for (int i = 0; i < n; ++i) {
        delta(i) = step;
        load.LoadStateIncrement(*x, delta, moved);
        load.ComputeQ(&moved, w);
        jac.K.col(i) = (q - base) * (-1.0 / step);
        delta(i) = 0;
    }
    ChStateDelta speed = *w;
    for (int i = 0; i < n; ++i) {
        speed(i) = (*w)(i) + step;
        load.ComputeQ(x, &speed);
        jac.R.col(i) = (q - base) * (-1.0 / step);
        speed(i) = (*w)(i);
    }
    load.ComputeQ(x, w);
}

}  // namespace

int ChLoad::LoadGetNumCoordsPosLevel() {
    return loader->GetLoadable()->GetLoadableNumCoordsPosLevel();
}

int ChLoad::LoadGetNumCoordsVelLevel() {
    return loader->GetLoadable()->GetLoadableNumCoordsVelLevel();
}

void ChLoad::LoadGetStateBlock_x(ChState& mD) {
    loader->GetLoadable()->LoadableGetStateBlockPosLevel(0, mD);
}

void ChLoad::LoadGetStateBlock_w(ChStateDelta& mD) {
    loader->GetLoadable()->LoadableGetStateBlockVelLevel(0, mD);
}

void ChLoad::LoadStateIncrement(const ChState& x, const ChStateDelta& dw, ChState& x_new) {
    loader->GetLoadable()->LoadableStateIncrement(0, x_new, x, 0, dw);
}

int ChLoad::LoadGetNumFieldCoords() {
    return loader->GetLoadable()->GetNumFieldCoords();
}

void ChLoad::ComputeQ(ChState* state_x, ChStateDelta* state_w) {
    loader->ComputeQ(state_x, state_w);
}

void ChLoad::ComputeJacobian(ChState* state_x, ChStateDelta* state_w) {
    Differentiate(*this, loader->Q, state_x, state_w);
}

void ChLoad::LoadIntLoadResidual_F(ChVectorDynamic<>& R, double c) {
    AddForce(loader->GetLoadable(), loader->Q, R, c);
}

void ChLoad::LoadIntLoadResidual_Mv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, double c) {
    if (m_jacobians)
        AddMassProduct(loader->GetLoadable(), m_jacobians->M, R, w, c);
}

void ChLoad::LoadIntLoadLumpedMass_Md(ChVectorDynamic<>& Md, double& err, double c) {
    if (m_jacobians)
        AddLumpedMass(loader->GetLoadable(), m_jacobians->M, Md, err, c);
}

void ChLoad::CreateJacobianMatrices() {
    if (!m_jacobians) {
        // create jacobian structure
        m_jacobians = new ChLoadJacobians;
        // set variables forsparse KRM block
        std::vector<ChVariables*> mvars;
        loader->GetLoadable()->LoadableGetVariables(mvars);
        m_jacobians->SetVariables(mvars);
    }
}

// -----------------------------------------------------------------------------

ChLoadCustom::ChLoadCustom(std::shared_ptr<ChLoadable> loadable_object) : loadable(loadable_object) {
    load_Q.setZero(LoadGetNumCoordsVelLevel());
}

int ChLoadCustom::LoadGetNumCoordsPosLevel() {
    return loadable->GetLoadableNumCoordsPosLevel();
}
int ChLoadCustom::LoadGetNumCoordsVelLevel() {
    return loadable->GetLoadableNumCoordsVelLevel();
}
void ChLoadCustom::LoadGetStateBlock_x(ChState& mD) {
    loadable->LoadableGetStateBlockPosLevel(0, mD);
}
void ChLoadCustom::LoadGetStateBlock_w(ChStateDelta& mD) {
    loadable->LoadableGetStateBlockVelLevel(0, mD);
}
void ChLoadCustom::LoadStateIncrement(const ChState& x, const ChStateDelta& dw, ChState& x_new) {
    loadable->LoadableStateIncrement(0, x_new, x, 0, dw);
}
int ChLoadCustom::LoadGetNumFieldCoords() {
    return loadable->GetNumFieldCoords();
}

void ChLoadCustom::ComputeJacobian(ChState* state_x, ChStateDelta* state_w) {
    Differentiate(*this, load_Q, state_x, state_w);
}

void ChLoadCustom::LoadIntLoadResidual_F(ChVectorDynamic<>& R, const double c) {
    AddForce(loadable, load_Q, R, c);
}

void ChLoadCustom::LoadIntLoadResidual_Mv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) {
    if (m_jacobians)
        AddMassProduct(loadable, m_jacobians->M, R, w, c);
}

void ChLoadCustom::LoadIntLoadLumpedMass_Md(ChVectorDynamic<>& Md, double& err, const double c) {
    if (m_jacobians)
        AddLumpedMass(loadable, m_jacobians->M, Md, err, c);
}

void ChLoadCustom::CreateJacobianMatrices() {
    if (!m_jacobians) {
        // create jacobian structure
        m_jacobians = new ChLoadJacobians;
        // set variables forsparse KRM block
        std::vector<ChVariables*> mvars;
        loadable->LoadableGetVariables(mvars);
        m_jacobians->SetVariables(mvars);
    }
}

// -----------------------------------------------------------------------------

ChLoadCustomMultiple::ChLoadCustomMultiple(std::vector<std::shared_ptr<ChLoadable>>& loadable_objects)
    : loadables(loadable_objects) {
    load_Q.setZero(LoadGetNumCoordsVelLevel());
}

ChLoadCustomMultiple::ChLoadCustomMultiple(std::shared_ptr<ChLoadable> loadableA,
                                           std::shared_ptr<ChLoadable> loadableB) {
    loadables.push_back(loadableA);
    loadables.push_back(loadableB);
    load_Q.setZero(LoadGetNumCoordsVelLevel());
}

ChLoadCustomMultiple::ChLoadCustomMultiple(std::shared_ptr<ChLoadable> loadableA,
                                           std::shared_ptr<ChLoadable> loadableB,
                                           std::shared_ptr<ChLoadable> loadableC) {
    loadables.push_back(loadableA);
    loadables.push_back(loadableB);
    loadables.push_back(loadableC);
    load_Q.setZero(LoadGetNumCoordsVelLevel());
}

int ChLoadCustomMultiple::LoadGetNumCoordsPosLevel() {
    int ndoftot = 0;
    for (int i = 0; i < loadables.size(); ++i)
        ndoftot += loadables[i]->GetLoadableNumCoordsPosLevel();
    return ndoftot;
}

int ChLoadCustomMultiple::LoadGetNumCoordsVelLevel() {
    int ndoftot = 0;
    for (int i = 0; i < loadables.size(); ++i)
        ndoftot += loadables[i]->GetLoadableNumCoordsVelLevel();
    return ndoftot;
}

void ChLoadCustomMultiple::LoadGetStateBlock_x(ChState& mD) {
    int ndoftot = 0;
    for (int i = 0; i < loadables.size(); ++i) {
        loadables[i]->LoadableGetStateBlockPosLevel(ndoftot, mD);
        ndoftot += loadables[i]->GetLoadableNumCoordsPosLevel();
    }
}

void ChLoadCustomMultiple::LoadGetStateBlock_w(ChStateDelta& mD) {
    int ndoftot = 0;
    for (int i = 0; i < loadables.size(); ++i) {
        loadables[i]->LoadableGetStateBlockVelLevel(ndoftot, mD);
        ndoftot += loadables[i]->GetLoadableNumCoordsVelLevel();
    }
}

void ChLoadCustomMultiple::LoadStateIncrement(const ChState& x, const ChStateDelta& dw, ChState& x_new) {
    int ndoftotx = 0;
    int ndoftotw = 0;
    for (int i = 0; i < loadables.size(); ++i) {
        loadables[i]->LoadableStateIncrement(ndoftotx, x_new, x, ndoftotw, dw);
        ndoftotx += loadables[i]->GetLoadableNumCoordsPosLevel();
        ndoftotw += loadables[i]->GetLoadableNumCoordsVelLevel();
    }
}

int ChLoadCustomMultiple::LoadGetNumFieldCoords() {
    return loadables[0]->GetNumFieldCoords();
}

void ChLoadCustomMultiple::ComputeJacobian(ChState* state_x, ChStateDelta* state_w) {
    Differentiate(*this, load_Q, state_x, state_w);
}

void ChLoadCustomMultiple::LoadIntLoadResidual_F(ChVectorDynamic<>& R, const double c) {
    AddForce(loadables, load_Q, R, c);
}

void ChLoadCustomMultiple::LoadIntLoadResidual_Mv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, const double c) {
    if (m_jacobians)
        AddMassProduct(loadables, m_jacobians->M, R, w, c);
}

void ChLoadCustomMultiple::LoadIntLoadLumpedMass_Md(ChVectorDynamic<>& Md, double& err, double c) {
    if (m_jacobians)
        AddLumpedMass(loadables, m_jacobians->M, Md, err, c);
}

void ChLoadCustomMultiple::CreateJacobianMatrices() {
    if (!m_jacobians) {
        // create jacobian structure
        m_jacobians = new ChLoadJacobians;
        // set variables for sparse KRM block appending them to mvars list
        std::vector<ChVariables*> mvars;
        for (int i = 0; i < loadables.size(); ++i)
            loadables[i]->LoadableGetVariables(mvars);
        m_jacobians->SetVariables(mvars);
    }
}

}  // end namespace chrono
