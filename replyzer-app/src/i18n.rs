//! UI language support.
//!
//! The source text is English and is the key: write `tr!("Connect")` in the code, and add the
//! translation to `locales/ja.json` (`"Connect": "接続"`). A missing translation falls back to
//! English. English is also the default language.
//!
//! Placeholders use `{name}`: `tr!("{n} events", n = count)`. The translation must use the same
//! names (the order may differ). Format the value first when it needs a format spec
//! (`n = format!("{:04X}", v)`).
//!
//! The test `catalog_matches_source` scans `src/` for `tr!("…")` and fails when a key has no
//! Japanese entry, an entry is no longer used, or the placeholders differ.
//!
//! Adding a language: add a variant to [`Lang`], a `locales/<code>.json`, and a line in
//! [`catalog`].

use std::collections::HashMap;
use std::fmt::Display;
use std::sync::OnceLock;
use std::sync::atomic::{AtomicU8, Ordering};

use serde::{Deserialize, Serialize};

/// egui's bundled fonts have no Japanese glyphs; add a system font as a fallback.
pub fn install_japanese_font(ctx: &eframe::egui::Context) {
    use eframe::egui::{FontData, FontDefinitions, FontFamily};
    let candidates = [
        "C:\\Windows\\Fonts\\YuGothM.ttc",
        "C:\\Windows\\Fonts\\meiryo.ttc",
        "C:\\Windows\\Fonts\\msgothic.ttc",
        "/System/Library/Fonts/ヒラギノ角ゴシック W3.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
    ];
    let Some(bytes) = candidates.iter().find_map(|p| std::fs::read(p).ok()) else {
        return;
    };
    let mut fonts = FontDefinitions::default();
    fonts.font_data.insert("jp".to_owned(), std::sync::Arc::new(FontData::from_owned(bytes)));
    for family in [FontFamily::Proportional, FontFamily::Monospace] {
        fonts.families.entry(family).or_default().push("jp".to_owned());
    }
    ctx.set_fonts(fonts);
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Lang {
    #[default]
    En,
    Ja,
}

impl Lang {
    pub const ALL: [Lang; 2] = [Lang::En, Lang::Ja];

    /// Name shown in the language menu (in its own language).
    pub fn native_name(self) -> &'static str {
        match self {
            Lang::En => "English",
            Lang::Ja => "日本語",
        }
    }

}

static CURRENT: AtomicU8 = AtomicU8::new(0);

pub fn set_lang(lang: Lang) {
    CURRENT.store(lang as u8, Ordering::Relaxed);
}

pub fn lang() -> Lang {
    match CURRENT.load(Ordering::Relaxed) {
        1 => Lang::Ja,
        _ => Lang::En,
    }
}

/// Translations of one language (`None` for the source language).
fn catalog(lang: Lang) -> Option<&'static HashMap<String, String>> {
    static JA: OnceLock<HashMap<String, String>> = OnceLock::new();
    match lang {
        Lang::En => None,
        Lang::Ja => Some(JA.get_or_init(|| parse(include_str!("../locales/ja.json")))),
    }
}

fn parse(json: &str) -> HashMap<String, String> {
    serde_json::from_str(json).expect("locale file is not a JSON object of strings")
}

/// Translates `src` into the current language (falls back to `src`).
pub fn tr(src: &'static str) -> &'static str {
    catalog(lang()).and_then(|c| c.get(src)).map(String::as_str).unwrap_or(src)
}

/// Replaces `{name}` in `text` with the values.
pub fn fill(text: &str, args: &[(&str, &dyn Display)]) -> String {
    let mut out = String::with_capacity(text.len() + 16);
    let mut rest = text;
    while let Some(open) = rest.find('{') {
        out.push_str(&rest[..open]);
        let after = &rest[open + 1..];
        match after.find('}') {
            Some(close) => {
                let name = &after[..close];
                match args.iter().find(|(k, _)| *k == name) {
                    Some((_, v)) => out.push_str(&v.to_string()),
                    None => out.push_str(&rest[open..open + close + 2]),
                }
                rest = &after[close + 1..];
            }
            None => {
                out.push_str(&rest[open..]);
                rest = "";
            }
        }
    }
    out.push_str(rest);
    out
}

/// `tr!("text")` → `&'static str`; `tr!("text {n}", n = value)` → `String`.
#[macro_export]
macro_rules! tr {
    ($src:literal) => {
        $crate::i18n::tr($src)
    };
    ($src:literal, $($name:ident = $value:expr),+ $(,)?) => {
        $crate::i18n::fill(
            $crate::i18n::tr($src),
            &[$((stringify!($name), &$value as &dyn ::std::fmt::Display)),+],
        )
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;
    use std::path::Path;

    #[test]
    fn fill_replaces_names() {
        assert_eq!(fill("DI {n} / AD {m}", &[("n", &3), ("m", &"x")]), "DI 3 / AD x");
        assert_eq!(fill("{unknown} {", &[]), "{unknown} {");
    }

    /// `tr!("...")` literals in the source (only plain literals; escapes `\"` and `\\` handled).
    fn source_keys() -> BTreeSet<String> {
        fn walk(dir: &Path, keys: &mut BTreeSet<String>) {
            for e in std::fs::read_dir(dir).unwrap() {
                let p = e.unwrap().path();
                if p.is_dir() {
                    walk(&p, keys);
                } else if p.extension().is_some_and(|x| x == "rs") {
                    // Comment lines (docs show examples) are skipped.
                    let text: String = std::fs::read_to_string(&p)
                        .unwrap()
                        .lines()
                        .filter(|l| !l.trim_start().starts_with("//"))
                        .flat_map(|l| [l, "\n"])
                        .collect();
                    let mut rest = text.as_str();
                    const NEEDLE: &str = concat!("tr", "!("); // split so this line is not a match
                    while let Some(i) = rest.find(NEEDLE) {
                        let word_start = !rest[..i].ends_with(|c: char| c.is_alphanumeric() || c == '_');
                        rest = rest[i + 4..].trim_start();
                        if !word_start || !rest.starts_with('"') {
                            continue;
                        }
                        rest = &rest[1..];
                        let mut key = String::new();
                        let mut chars = rest.char_indices();
                        while let Some((j, c)) = chars.next() {
                            match c {
                                '\\' => match chars.next() {
                                    Some((_, 'n')) => key.push('\n'),
                                    Some((_, c)) => key.push(c),
                                    None => {}
                                },
                                '"' => {
                                    rest = &rest[j + 1..];
                                    break;
                                }
                                c => key.push(c),
                            }
                        }
                        keys.insert(key);
                    }
                }
            }
        }
        let mut keys = BTreeSet::new();
        walk(&Path::new(env!("CARGO_MANIFEST_DIR")).join("src"), &mut keys);
        keys
    }

    fn placeholders(s: &str) -> BTreeSet<&str> {
        s.split('{').skip(1).filter_map(|p| p.split_once('}').map(|(n, _)| n)).collect()
    }

    #[test]
    fn catalog_matches_source() {
        let keys = source_keys();
        let ja = catalog(Lang::Ja).unwrap();
        let missing: Vec<_> = keys.iter().filter(|k| !ja.contains_key(*k)).collect();
        let unused: Vec<_> = ja.keys().filter(|k| !keys.contains(*k)).collect();
        let bad: Vec<_> = ja.iter().filter(|(k, v)| placeholders(k) != placeholders(v)).map(|(k, _)| k).collect();
        assert!(
            missing.is_empty() && unused.is_empty() && bad.is_empty(),
            "locales/ja.json: missing {missing:#?}\nunused {unused:#?}\nplaceholders differ {bad:#?}"
        );
    }
}
