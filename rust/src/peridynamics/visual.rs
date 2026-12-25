//! Glyphs of the nodes and bonds of one matter, after the ChGlyphs classes
//! of Chrono::Peridynamics: ChVisualPeriBB, ChVisualPeriBBimplicit,
//! ChVisualPeriLinearElastic, ChVisualPeriLiquid and
//! ChVisualPeriSpringsBreakable for the nodes, and the classes with the
//! suffix `Bonds` for the bonds.
use super::*;
use crate::{color::Color, glyphs::Glyphs};

/// A node value that a visual attaches to its glyphs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Field {
    /// Node velocity (m/s).
    Velocity,
    /// Node acceleration over the last step (m/s²).
    Acceleration,
    /// Dilatation of a linear elastic part.
    Dilation,
    /// Density of a liquid part (kg/m³).
    Density,
}

/// Name and false-color range of an attached field (ChProperty).
#[derive(Debug, Clone, PartialEq)]
pub struct Range {
    pub name: String,
    pub min: f64,
    pub max: f64,
}

impl Field {
    /// The default arguments of AttachVelocity, AttachAcceleration,
    /// AttachDilation and AttachDensity: 0 to 1, and 0 to 1000 for the
    /// density.
    pub fn range(self) -> Range {
        let (name, max) = match self {
            Self::Velocity => ("Velocity", 1.),
            Self::Acceleration => ("Acceleration", 1.),
            Self::Dilation => ("Dilation", 1.),
            Self::Density => ("Density", 1000.),
        };
        Range {
            name: name.into(),
            min: 0.,
            max,
        }
    }
}

/// The values of one attached field, one per glyph.
#[derive(Debug, Clone, PartialEq)]
pub enum Values {
    Scalar(Vec<f64>),
    Vector(Vec<Vec3>),
}

/// One attached field with its range.
#[derive(Debug, Clone, PartialEq)]
pub struct Property {
    pub range: Range,
    pub values: Values,
}

/// Point glyphs of the nodes of one matter.
#[derive(Debug, Clone)]
pub struct NodeGlyphs {
    /// Always [Glyphs::Points].
    pub glyphs: Glyphs,
    /// The node of each glyph.
    pub nodes: Vec<usize>,
    /// The attached fields in the order of the attach calls.
    pub properties: Vec<Property>,
}

/// Vector glyphs of the bonds of one matter, from node `a` to node `b`.
#[derive(Debug, Clone)]
pub struct BondGlyphs {
    /// Always [Glyphs::Vectors].
    pub glyphs: Glyphs,
    /// The bond of each glyph, an index of [System::bonds].
    pub bonds: Vec<usize>,
}

/// Settings of the node glyphs of one matter.
#[derive(Debug, Clone, PartialEq)]
pub struct NodeVisual {
    /// Index of the [Part]; 0 for a system of one law.
    pub part: usize,
    /// Glyph color. `None` takes the default of the C++ class: red for a
    /// liquid, white for the others.
    pub color: Option<Color>,
    /// Draw the nodes that have a collision model
    /// ([NodeAttributes::is_colliding]).
    pub draw_colliding: bool,
    /// Draw the other nodes.
    pub draw_noncolliding: bool,
    /// The compiled values. Accelerations: ChPeridynamics::
    /// IntStateScatterAcceleration skips the free nodes and gives the k-th
    /// fixed node the acceleration of the k-th free one
    /// (ChPeridynamics.cpp:475). ChVisualPeriLiquid ignores its color and its
    /// AttachDensity writes the maximum and the name into the acceleration
    /// range (ChMatterPeriLiquid.h:109-111), which dereferences a null
    /// pointer without an attached acceleration: such a visual is rejected.
    pub compiled_quirks: bool,
    fields: Vec<(Field, Range)>,
}

impl NodeVisual {
    /// The defaults of the C++ classes: every node, no attached field.
    pub fn new(part: usize) -> Self {
        Self {
            part,
            color: None,
            draw_colliding: true,
            draw_noncolliding: true,
            compiled_quirks: false,
            fields: Vec::new(),
        }
    }

    /// Attach a field with its false-color range ([Field::range] gives the
    /// default). Rejected, with the visual unchanged, for a range that is
    /// not finite or a field attached before (the C++ would leave the first
    /// property without values).
    pub fn attach(&mut self, field: Field, range: Range) -> Result<(), Error> {
        if !(range.min.is_finite() && range.max.is_finite())
            || self.fields.iter().any(|(f, _)| *f == field)
        {
            return Err(Error::InvalidInput);
        }
        self.fields.push((field, range));
        Ok(())
    }

    /// The glyphs of the current state, in the node order of the part.
    /// Rejected for an unknown part, a dilation outside a linear elastic
    /// part or a density outside a liquid part. The C++ classes show the
    /// dilation and density of the last force evaluation, at the start of
    /// the last step; these are the values at the drawn positions.
    pub fn glyphs(&self, model: &System) -> Result<NodeGlyphs, Error> {
        let kind = model.matter_kind(self.part).ok_or(Error::InvalidInput)?;
        let liquid = kind == MatterKind::Liquid;
        if self.fields.iter().any(|(f, _)| match f {
            Field::Dilation => kind != MatterKind::Linear,
            Field::Density => !liquid,
            _ => false,
        }) {
            return Err(Error::InvalidInput);
        }
        let mut ranges: Vec<Range> = self.fields.iter().map(|(_, r)| r.clone()).collect();
        let place = |field| self.fields.iter().position(|(f, _)| *f == field);
        if self.compiled_quirks {
            if let Some(density) = place(Field::Density) {
                let acceleration = place(Field::Acceleration).ok_or(Error::InvalidInput)?;
                // Attached later, the acceleration has a null pointer too.
                if acceleration > density {
                    return Err(Error::InvalidInput);
                }
                let given = ranges[density].clone();
                ranges[density] = Range {
                    name: String::new(),
                    min: given.min,
                    max: 1.,
                };
                ranges[acceleration].max = given.max;
                ranges[acceleration].name = given.name;
            }
        }
        let color = match self.color {
            Some(color) if !(liquid && self.compiled_quirks) => color,
            _ if liquid => Color::new(1., 0., 0.),
            _ => Color::WHITE,
        };
        let nodes: Vec<usize> = model
            .members(self.part)
            .filter(|&i| {
                if model.colliding[i] {
                    self.draw_colliding
                } else {
                    self.draw_noncolliding
                }
            })
            .collect();
        let mut properties = Vec::with_capacity(ranges.len());
        for ((field, _), range) in self.fields.iter().zip(ranges) {
            let pick = |all: &[Vec3]| Values::Vector(nodes.iter().map(|&i| all[i]).collect());
            let values = match field {
                Field::Velocity => {
                    Values::Vector(nodes.iter().map(|&i| model.nodes[i].velocity).collect())
                }
                Field::Acceleration if self.compiled_quirks => {
                    pick(&model.compiled_accelerations())
                }
                Field::Acceleration => pick(&model.accelerations),
                Field::Dilation => {
                    let states = model.linear_states(self.part)?;
                    Values::Scalar(nodes.iter().map(|&i| states[i].dilatation).collect())
                }
                Field::Density => Values::Scalar(
                    nodes
                        .iter()
                        .map(|&i| model.response.liquid[i].density)
                        .collect(),
                ),
            };
            properties.push(Property { range, values });
        }
        let points = nodes.iter().map(|&i| (model.nodes[i].position, color));
        Ok(NodeGlyphs {
            glyphs: Glyphs::Points(points.collect()),
            nodes,
            properties,
        })
    }
}

/// Settings of the bond glyphs of one matter: red broken bonds, blue
/// unbroken ones, and for an implicit part cyan active and orange fractured
/// ones.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BondVisual {
    /// Index of the [Part]; 0 for a system of one law.
    pub part: usize,
    pub draw_broken: bool,
    /// `draw_unbroken`, and `draw_active` of ChVisualPeriBBimplicitBonds.
    pub draw_unbroken: bool,
    /// `draw_fractured` of ChVisualPeriBBimplicitBonds: bonds of an implicit
    /// part that only push. No effect on the other parts.
    pub draw_fractured: bool,
    /// Draw every broken bond. The C++ container erases a broken bond at the
    /// next step, so by default only the bonds broken by the last step are
    /// drawn.
    pub keep_broken: bool,
}

impl BondVisual {
    /// The defaults of the C++ classes: only broken bonds.
    pub fn new(part: usize) -> Self {
        Self {
            part,
            draw_broken: true,
            draw_unbroken: false,
            draw_fractured: false,
            keep_broken: false,
        }
    }

    /// The glyphs of the current state in bond order. Rejected for an
    /// unknown part.
    pub fn glyphs(&self, model: &System) -> Result<BondGlyphs, Error> {
        self.glyphs_in(model, 0..model.bonds.len())
    }

    /// [BondVisual::glyphs] of the bonds with an index in `range`, cut to
    /// the bonds that exist.
    pub fn glyphs_in(
        &self,
        model: &System,
        range: std::ops::Range<usize>,
    ) -> Result<BondGlyphs, Error> {
        let implicit = match model.matter_kind(self.part) {
            Some(kind) => kind == MatterKind::Implicit,
            None => return Err(Error::InvalidInput),
        };
        let end = range.end.min(model.bonds.len());
        let (mut vectors, mut bonds) = (Vec::new(), Vec::new());
        for i in range.start.min(end)..end {
            let bond = &model.bonds[i];
            if bond.material != self.part {
                continue;
            }
            let (draw, color) = if bond.broken {
                let present = self.keep_broken || model.fresh_breaks.binary_search(&i).is_ok();
                (self.draw_broken && present, Color::new(1., 0., 0.))
            } else if !implicit {
                (self.draw_unbroken, Color::new(0., 0., 1.))
            } else if bond.fractured {
                (self.draw_fractured, Color::new(1., 0.5, 0.))
            } else {
                (self.draw_unbroken, Color::new(0.15, 0.84, 1.))
            };
            if draw {
                let a = model.nodes[bond.a].position;
                vectors.push((a, model.nodes[bond.b].position - a, color));
                bonds.push(i);
            }
        }
        Ok(BondGlyphs {
            glyphs: Glyphs::Vectors(vectors),
            bonds,
        })
    }
}
