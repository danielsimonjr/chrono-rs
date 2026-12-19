/*
Bullet Continuous Collision Detection and Physics Library
Copyright (c) 2003-2008 Erwin Coumans  http://continuousphysics.com/Bullet/

This software is provided 'as-is', without any express or implied warranty.
In no event will the authors be held liable for any damages arising from the
use of this software.
Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely,
subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not
claim that you wrote the original software. If you use this software in a
product, an acknowledgment in the product documentation would be appreciated
but is not required.
2. Altered source versions must be plainly marked as such, and must not be
misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
*/

//! Altered Rust scalar vector arithmetic shared by Bullet-compatible collision routines.
use crate::math::Vec3;

#[derive(Clone, Copy, Debug, Default)]
pub(super) struct V(pub(super) f32, pub(super) f32, pub(super) f32);
impl std::ops::Add for V {
    type Output = Self;
    fn add(self, v: Self) -> Self {
        V(self.0 + v.0, self.1 + v.1, self.2 + v.2)
    }
}

impl std::ops::Sub for V {
    type Output = Self;
    fn sub(self, v: Self) -> Self {
        V(self.0 - v.0, self.1 - v.1, self.2 - v.2)
    }
}

impl std::ops::Neg for V {
    type Output = Self;
    fn neg(self) -> Self {
        V(-self.0, -self.1, -self.2)
    }
}

impl std::ops::Mul<f32> for V {
    type Output = Self;
    fn mul(self, t: f32) -> Self {
        V(self.0 * t, self.1 * t, self.2 * t)
    }
}

impl V {
    pub(super) fn narrow(p: Vec3) -> Self {
        V(p.x as f32, p.y as f32, p.z as f32)
    }
    pub(super) fn dot(self, v: V) -> f32 {
        self.0 * v.0 + self.1 * v.1 + self.2 * v.2
    }
    pub(super) fn cross(self, v: V) -> V {
        V(
            self.1 * v.2 - self.2 * v.1,
            self.2 * v.0 - self.0 * v.2,
            self.0 * v.1 - self.1 * v.0,
        )
    }
    pub(super) fn sq(self) -> f32 {
        self.dot(self)
    }
    pub(super) fn len(self) -> f32 {
        self.sq().sqrt()
    }
    pub(super) fn unit(self) -> V {
        self * self.len().recip()
    }
}
