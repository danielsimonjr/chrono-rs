//! `ChParserURDF::CustomProcess`: elements of the URDF text that the model does not use, such as `gazebo`.
use super::{Parser, Result, XmlContent, XmlDocument, XmlElement};
use crate::physics::System;

/// `ChParserURDF::CustomProcessor`.
pub trait CustomProcessor {
    /// `Process`: called for each element with the system that the parser has populated. Changes of the element go to
    /// the document that [Parser::custom_process] returns.
    fn process(&mut self, element: &mut XmlElement, system: &mut System);
}

impl<F: FnMut(&mut XmlElement, &mut System)> CustomProcessor for F {
    fn process(&mut self, element: &mut XmlElement, system: &mut System) {
        self(element, system);
    }
}

impl Parser {
    /// The document that the parser was made from.
    pub(crate) fn document(&self) -> Result<XmlDocument> {
        let text = self.xml_string();
        crate::xml::document::parse(text.strip_suffix('\n').unwrap_or(text))
    }

    /// `CustomProcess`: call `processor` for every direct child element of the robot named `key`, in the order of the
    /// text, and return the document with its changes. The parser keeps its text and its model.
    ///
    /// The system must be populated first; C++ gives the callback a null reference before. A document that is no XML
    /// after the changes is refused, but what the processor did to the system stays.
    pub fn custom_process(
        &self,
        key: &str,
        processor: &mut dyn CustomProcessor,
        system: &mut System,
    ) -> Result<XmlDocument> {
        if self.population().is_none() {
            return Err("the system is not populated".into());
        }
        let mut document = self.document()?;
        for item in &mut document.root.content {
            if let XmlContent::Element(element) = item {
                if element.name == key {
                    processor.process(element, system);
                }
            }
        }
        document.check()?;
        Ok(document)
    }
}
