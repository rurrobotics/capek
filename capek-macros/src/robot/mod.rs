//! `robot!`: a robot's topics, tasks, `init` and struct from one block.

mod generate;
mod parse;

use proc_macro2::TokenStream;
use syn::Result;

/// Expands `robot!`.
pub fn expand(input: TokenStream) -> Result<TokenStream> {
    generate::generate(syn::parse2(input)?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use quote::quote;

    /// The robot of `examples/src/bin/robot.rs`.
    fn ninja() -> TokenStream {
        quote! {
            name: Ninja,
            commands {
                drive: DriveCommand,
            }
            components {
                drivetrain: Drivetrain {
                    commands: drive,
                    left: Stepper {
                        steps_per_rev: 400,
                        driver: StepDir { step: PIN_6, dir: PIN_5, en: PIN_10 },
                    },
                    right: Stepper {
                        steps_per_rev: 400,
                        invert: true,
                        driver: StepDir { step: PIN_27, dir: PIN_28, en: PIN_12 },
                    },
                    geometry: Differential::new(56.mm(), 159.mm()),
                    profile: SCurve { max_speed: 400.mm_per_s(), accel: 1200.mm_per_s2(), jerk: 8000.mm_per_s3() },
                    strategy: Buffered { horizon: Duration::from_millis(20) },
                },
                starter: Button { pin: PIN_16, debounce: Duration::from_millis(20) },
            }
            sensors {
                proximity: Proximity {
                    sensor: Hcsr04 { trig: PIN_21, echo: PIN_19 },
                    filter: Ema = Ema::new(0.2),
                    period: Duration::from_millis(60),
                    on: {
                        Below(60.mm()) => drive.send(DriveCommand::Stop),
                        Above(80.mm()) => drive.send(DriveCommand::Start),
                        Error => drive.send(DriveCommand::Stop),
                    },
                },
            }
            peripherals {
                led: PIN_25,
            }
        }
    }

    /// The expansion matches `tests/snapshots/ninja.rs`. After an intended
    /// change, `CAPEK_BLESS=1 cargo test -p capek-macros` rewrites it.
    #[test]
    fn ninja_expansion_matches_its_snapshot() {
        let code = expand(ninja()).unwrap().to_string();
        let file = syn2::parse_file(&code).expect("the expansion parses as a file");
        let pretty = prettyplease::unparse(&file);
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/snapshots/ninja.rs");
        if std::env::var_os("CAPEK_BLESS").is_some() {
            std::fs::write(path, &pretty).unwrap();
        }
        let snapshot = std::fs::read_to_string(path).expect("run once with CAPEK_BLESS=1");
        assert!(
            pretty == snapshot,
            "the expansion changed; check it and bless it with CAPEK_BLESS=1"
        );
    }
}
