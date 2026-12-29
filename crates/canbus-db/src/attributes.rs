//! Attributes: what DBC files say besides the layout of messages.

/// The value of an attribute.
#[derive(Debug, Clone, PartialEq)]
pub enum AttributeValue {
    /// A whole number.
    Int(i64),
    /// A number.
    Float(f64),
    /// A text, or one of the choices of an [`AttributeType::Enum`].
    Text(String),
}

impl AttributeValue {
    /// The number, if it is one.
    #[allow(clippy::cast_precision_loss)]
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Int(value) => Some(*value as f64),
            Self::Float(value) => Some(*value),
            Self::Text(_) => None,
        }
    }

    /// The text, if it is one.
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Self::Text(text) => Some(text),
            _ => None,
        }
    }
}

/// The attributes of a message, signal, node or the whole database, by name.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Attributes(Vec<(String, AttributeValue)>);

impl Attributes {
    /// No attributes.
    pub fn new() -> Self {
        Self::default()
    }

    /// The value of an attribute, unless it has the default.
    pub fn get(&self, name: &str) -> Option<&AttributeValue> {
        let entry = self.0.iter().find(|(n, _)| n == name);
        entry.map(|(_, value)| value)
    }

    /// Sets an attribute.
    pub fn insert(&mut self, name: impl Into<String>, value: AttributeValue) {
        let name = name.into();
        match self.0.iter_mut().find(|(n, _)| *n == name) {
            Some(entry) => entry.1 = value,
            None => self.0.push((name, value)),
        }
    }

    /// Takes an attribute away.
    pub fn remove(&mut self, name: &str) -> Option<AttributeValue> {
        let at = self.0.iter().position(|(n, _)| n == name)?;
        Some(self.0.remove(at).1)
    }

    /// All of them, as in the file.
    pub fn iter(&self) -> impl Iterator<Item = (&str, &AttributeValue)> {
        self.0.iter().map(|(name, value)| (name.as_str(), value))
    }

    /// Whether there are none.
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

/// What has an attribute.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum AttributeOwner {
    /// The database.
    Database,
    /// Each node.
    Node,
    /// Each message.
    Message,
    /// Each signal.
    Signal,
    /// Each environment variable.
    Environment,
}

/// Which values an attribute can have.
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum AttributeType {
    /// Whole numbers between two.
    Int(i64, i64),
    /// The same, shown as hexadecimal.
    Hex(i64, i64),
    /// Numbers between two.
    Float(f64, f64),
    /// Any text.
    Text,
    /// One of these texts.
    Enum(Vec<String>),
}

/// An attribute that a database defines.
#[derive(Debug, Clone, PartialEq)]
pub struct AttributeDefinition {
    /// The name.
    pub name: String,
    /// What has it.
    pub owner: AttributeOwner,
    /// Which values it can have.
    pub value_type: AttributeType,
    /// The value of whatever doesn't have another.
    pub default: Option<AttributeValue>,
}
