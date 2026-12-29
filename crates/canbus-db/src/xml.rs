//! What the XML formats share.

use roxmltree::{Document, Node};

use crate::error::{DbError, Problem, Result};

/// Reads a document. Mistakes in the XML itself can't be tolerated.
pub(crate) fn parse(text: &str) -> Result<Document<'_>> {
    Document::parse(text).map_err(|e| {
        let line = usize::try_from(e.pos().row).ok();
        DbError::Invalid(Problem::new(line, format!("invalid XML: {e}")))
    })
}

pub(crate) fn line(node: Node<'_, '_>) -> usize {
    let position = node.document().text_pos_at(node.range().start);
    position.row as usize
}

pub(crate) fn problem(node: Node<'_, '_>, text: impl Into<String>) -> Problem {
    Problem::new(line(node), text)
}

/// The children with this name, whatever their namespace.
pub(crate) fn children<'a, 'i>(
    node: Node<'a, 'i>,
    name: &str,
) -> impl Iterator<Item = Node<'a, 'i>> {
    node.children()
        .filter(move |child| child.is_element() && child.tag_name().name() == name)
}

/// All text in an element, also in elements within it.
pub(crate) fn all_text(node: Node<'_, '_>) -> String {
    let texts = node.descendants().filter(Node::is_text);
    texts.filter_map(|node| node.text()).collect()
}
