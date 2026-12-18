#![forbid(unsafe_code)]

//! Deterministic owner-supplied unit-economics calculations.
//!
//! This crate is a small Rust compatibility port of the single-offer calculation
//! in the Business Launchpad prototype. It is not an accounting ledger, forecast,
//! tax engine, lending decision, legal-compliance determination, or guarantee of
//! profitability. Currency metadata is a scenario display declaration only; it
//! is not a qualified Mycelix Finance currency profile or payment-settlement proof.

use std::fmt;

/// Preserve the JavaScript reference calculator's exact integer input/output ceiling.
pub const MAX_SAFE_INTEGER: u64 = 9_007_199_254_740_991;
pub const MAX_MINOR_UNIT_EXPONENT: u8 = 6;

const SCOPE_LIMITATIONS: &[&str] = &[
    "This is a contribution and fixed-cost worksheet, not a full accounting ledger.",
    "The monthly result is before tax, financing/debt service, depreciation, and owner draw unless those items are explicitly included in supplied costs.",
    "The funding gap is setup costs plus the owner-entered working-capital buffer less available startup cash; it does not calculate extra runway for slow sales or operating losses and is not a lending decision.",
    "Currency-code shape is checked, but currency validity, tax treatment, and jurisdictional rules must come from a separately verified jurisdiction pack.",
    "This is a single-offer model with one average selling price and one average variable cost per unit; product/service mix, inventory-specific costing, and capacity constraints are not modeled.",
    "Planned units are an owner-supplied scenario, not a demand prediction or guarantee of sales.",
];

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AnalysisError {
    pub code: &'static str,
    pub field: Option<&'static str>,
    pub message: &'static str,
}

impl AnalysisError {
    const fn new(code: &'static str, field: Option<&'static str>, message: &'static str) -> Self {
        Self { code, field, message }
    }
}

impl fmt::Display for AnalysisError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.field {
            Some(field) => write!(f, "{} ({}): {}", self.code, field, self.message),
            None => write!(f, "{}: {}", self.code, self.message),
        }
    }
}

impl std::error::Error for AnalysisError {}

/// Currency declaration for a local scenario only.
///
/// The three-letter shape check is intentionally not an ISO 4217 lookup and does
/// not admit a corresponding Mycelix Finance wire profile.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ScenarioCurrency {
    code: String,
    minor_unit_exponent: u8,
}

impl ScenarioCurrency {
    pub fn new(code: impl Into<String>, minor_unit_exponent: u8) -> Result<Self, AnalysisError> {
        let code = code.into();
        if code.len() != 3 || !code.bytes().all(|byte| byte.is_ascii_uppercase()) {
            return Err(AnalysisError::new(
                "invalid_currency_code",
                Some("currency.code"),
                "Currency code must be three uppercase ASCII letters. This shape check does not verify that it is a valid or supported currency.",
            ));
        }
        if minor_unit_exponent > MAX_MINOR_UNIT_EXPONENT {
            return Err(AnalysisError::new(
                "invalid_currency_precision",
                Some("currency.minorUnitExponent"),
                "Currency minor-unit exponent must be an integer from 0 through 6.",
            ));
        }
        Ok(Self { code, minor_unit_exponent })
    }

    pub fn code(&self) -> &str {
        &self.code
    }

    pub const fn minor_unit_exponent(&self) -> u8 {
        self.minor_unit_exponent
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CostCoverage {
    CompleteForDeclaredScope,
    Partial { omitted_categories: Vec<String> },
}

impl CostCoverage {
    fn normalized(&self) -> Result<CostCoverageReport, AnalysisError> {
        match self {
            Self::CompleteForDeclaredScope => Ok(CostCoverageReport {
                level: CostCoverageLevel::CompleteForDeclaredScope,
                omitted_categories: Vec::new(),
            }),
            Self::Partial { omitted_categories } => {
                if omitted_categories.is_empty() {
                    return Err(AnalysisError::new(
                        "incomplete_costs_not_described",
                        Some("costCoverage.omittedCategories"),
                        "Partial cost coverage must name the omitted or unknown cost categories.",
                    ));
                }
                let cleaned: Vec<String> = omitted_categories
                    .iter()
                    .map(|value| value.trim().to_owned())
                    .collect();
                if cleaned.iter().any(String::is_empty) {
                    return Err(AnalysisError::new(
                        "invalid_omitted_categories",
                        Some("costCoverage.omittedCategories"),
                        "Omitted cost categories must be non-empty strings.",
                    ));
                }
                Ok(CostCoverageReport {
                    level: CostCoverageLevel::Partial,
                    omitted_categories: cleaned,
                })
            }
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CostCoverageLevel {
    CompleteForDeclaredScope,
    Partial,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CostCoverageReport {
    pub level: CostCoverageLevel,
    pub omitted_categories: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BusinessModel {
    pub currency: ScenarioCurrency,
    pub selling_price_per_unit_minor: u64,
    pub variable_cost_per_unit_minor: u64,
    pub fixed_monthly_costs_minor: u64,
    pub planned_units_per_month: u64,
    pub setup_costs_minor: u64,
    pub initial_working_capital_buffer_minor: u64,
    pub available_cash_for_startup_minor: u64,
    pub cost_coverage: CostCoverage,
}

impl BusinessModel {
    fn validate(&self) -> Result<CostCoverageReport, AnalysisError> {
        let numeric_fields = [
            ("sellingPricePerUnitMinor", self.selling_price_per_unit_minor),
            ("variableCostPerUnitMinor", self.variable_cost_per_unit_minor),
            ("fixedMonthlyCostsMinor", self.fixed_monthly_costs_minor),
            ("plannedUnitsPerMonth", self.planned_units_per_month),
            ("setupCostsMinor", self.setup_costs_minor),
            ("initialWorkingCapitalBufferMinor", self.initial_working_capital_buffer_minor),
            ("availableCashForStartupMinor", self.available_cash_for_startup_minor),
        ];
        for (field, value) in numeric_fields {
            if value > MAX_SAFE_INTEGER {
                return Err(AnalysisError::new(
                    "invalid_amount",
                    Some(field),
                    "Amounts and quantities must be non-negative exact integers within the supported safe-integer range.",
                ));
            }
        }
        self.cost_coverage.normalized()
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum BreakEven {
    Reachable { units_per_month: u64 },
    Unreachable { reason: &'static str },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnitEconomics {
    pub selling_price_per_unit_minor: u64,
    pub variable_cost_per_unit_minor: u64,
    pub contribution_per_unit_minor: i128,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnitPlan {
    pub period: &'static str,
    pub planned_sales: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MonthlyScenario {
    pub revenue_minor: u64,
    pub variable_costs_minor: u64,
    pub contribution_minor: i128,
    pub fixed_costs_minor: u64,
    pub operating_result_before_excluded_items_minor: i128,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StartupRequirement {
    pub setup_costs_minor: u64,
    pub working_capital_buffer_minor: u64,
    pub required_cash_minor: u64,
    pub available_cash_minor: u64,
    pub funding_gap_minor: u64,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BusinessReport {
    pub schema_version: u8,
    pub currency: ScenarioCurrency,
    pub units: UnitPlan,
    pub unit_economics: UnitEconomics,
    pub monthly_scenario: MonthlyScenario,
    pub break_even: BreakEven,
    pub startup: StartupRequirement,
    pub cost_coverage: CostCoverageReport,
    pub scope_limitations: Vec<&'static str>,
}

fn checked_safe_u64(value: u128, field: &'static str) -> Result<u64, AnalysisError> {
    if value > u128::from(MAX_SAFE_INTEGER) {
        return Err(AnalysisError::new(
            "calculation_overflow",
            Some(field),
            "Calculated value exceeds the supported exact integer range.",
        ));
    }
    Ok(value as u64)
}

fn checked_safe_i128(value: i128, field: &'static str) -> Result<i128, AnalysisError> {
    if value > i128::from(MAX_SAFE_INTEGER) || value < -i128::from(MAX_SAFE_INTEGER) {
        return Err(AnalysisError::new(
            "calculation_overflow",
            Some(field),
            "Calculated value exceeds the supported exact integer range.",
        ));
    }
    Ok(value)
}

/// Analyze a single-offer business scenario using exact integer minor units.
///
/// This deliberately mirrors the bounded single-offer calculations in the
/// Business Launchpad JavaScript reference. It does not model sales mix, demand,
/// tax, debt service, owner draw, inventory valuation or actual cash collection.
pub fn analyze_business_model(model: &BusinessModel) -> Result<BusinessReport, AnalysisError> {
    let cost_coverage = model.validate()?;

    let price = u128::from(model.selling_price_per_unit_minor);
    let unit_variable_cost = u128::from(model.variable_cost_per_unit_minor);
    let units = u128::from(model.planned_units_per_month);
    let fixed = u128::from(model.fixed_monthly_costs_minor);
    let setup = u128::from(model.setup_costs_minor);
    let working_capital = u128::from(model.initial_working_capital_buffer_minor);

    let revenue = checked_safe_u64(
        price.checked_mul(units).ok_or_else(|| AnalysisError::new(
            "calculation_overflow", Some("revenueMinor"), "Revenue multiplication overflowed."
        ))?,
        "revenueMinor",
    )?;
    let variable_costs = checked_safe_u64(
        unit_variable_cost.checked_mul(units).ok_or_else(|| AnalysisError::new(
            "calculation_overflow", Some("variableCostsMinor"), "Variable-cost multiplication overflowed."
        ))?,
        "variableCostsMinor",
    )?;

    let unit_contribution = i128::from(model.selling_price_per_unit_minor)
        - i128::from(model.variable_cost_per_unit_minor);
    let planned_contribution = i128::from(revenue) - i128::from(variable_costs);
    let operating_result = checked_safe_i128(
        planned_contribution - i128::from(model.fixed_monthly_costs_minor),
        "operatingResultBeforeExcludedItemsMinor",
    )?;
    let required_cash = checked_safe_u64(
        setup.checked_add(working_capital).ok_or_else(|| AnalysisError::new(
            "calculation_overflow", Some("requiredCashMinor"), "Startup cash requirement overflowed."
        ))?,
        "requiredCashMinor",
    )?;
    let funding_gap = required_cash.saturating_sub(model.available_cash_for_startup_minor);

    let break_even = if unit_contribution > 0 {
        let contribution = u128::try_from(unit_contribution)
            .expect("positive contribution fits in u128");
        let needed = if fixed == 0 { 0 } else { fixed.div_ceil(contribution) };
        BreakEven::Reachable {
            units_per_month: checked_safe_u64(needed, "breakEvenUnitsPerMonth")?,
        }
    } else {
        BreakEven::Unreachable { reason: "unit_contribution_not_positive" }
    };

    Ok(BusinessReport {
        schema_version: 1,
        currency: model.currency.clone(),
        units: UnitPlan { period: "month", planned_sales: model.planned_units_per_month },
        unit_economics: UnitEconomics {
            selling_price_per_unit_minor: model.selling_price_per_unit_minor,
            variable_cost_per_unit_minor: model.variable_cost_per_unit_minor,
            contribution_per_unit_minor: checked_safe_i128(unit_contribution, "contributionPerUnitMinor")?,
        },
        monthly_scenario: MonthlyScenario {
            revenue_minor: revenue,
            variable_costs_minor: variable_costs,
            contribution_minor: checked_safe_i128(planned_contribution, "contributionMinor")?,
            fixed_costs_minor: model.fixed_monthly_costs_minor,
            operating_result_before_excluded_items_minor: operating_result,
        },
        break_even,
        startup: StartupRequirement {
            setup_costs_minor: model.setup_costs_minor,
            working_capital_buffer_minor: model.initial_working_capital_buffer_minor,
            required_cash_minor: required_cash,
            available_cash_minor: model.available_cash_for_startup_minor,
            funding_gap_minor: funding_gap,
        },
        cost_coverage,
        scope_limitations: SCOPE_LIMITATIONS.to_vec(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn model(
        price: u64,
        variable: u64,
        fixed: u64,
        units: u64,
        setup: u64,
        buffer: u64,
        cash: u64,
        coverage: CostCoverage,
    ) -> BusinessModel {
        BusinessModel {
            currency: ScenarioCurrency::new("ZAR", 2).expect("valid scenario currency shape"),
            selling_price_per_unit_minor: price,
            variable_cost_per_unit_minor: variable,
            fixed_monthly_costs_minor: fixed,
            planned_units_per_month: units,
            setup_costs_minor: setup,
            initial_working_capital_buffer_minor: buffer,
            available_cash_for_startup_minor: cash,
            cost_coverage: coverage,
        }
    }

    fn complete() -> CostCoverage { CostCoverage::CompleteForDeclaredScope }

    #[test]
    fn matches_launchpad_service_golden_vector() {
        let report = analyze_business_model(&model(18_000, 6_000, 90_000, 50, 250_000, 300_000, 600_000, CostCoverage::Partial {
            omitted_categories: vec!["owner labor".into(), "tax".into()],
        })).expect("valid service scenario");
        assert_eq!(report.units.period, "month");
        assert_eq!(report.units.planned_sales, 50);
        assert_eq!(report.unit_economics.contribution_per_unit_minor, 12_000);
        assert_eq!(report.monthly_scenario.revenue_minor, 900_000);
        assert_eq!(report.monthly_scenario.variable_costs_minor, 300_000);
        assert_eq!(report.monthly_scenario.contribution_minor, 600_000);
        assert_eq!(report.monthly_scenario.operating_result_before_excluded_items_minor, 510_000);
        assert_eq!(report.break_even, BreakEven::Reachable { units_per_month: 8 });
        assert_eq!(report.startup.required_cash_minor, 550_000);
        assert_eq!(report.startup.funding_gap_minor, 0);
        assert_eq!(report.cost_coverage.omitted_categories, vec!["owner labor", "tax"]);
    }

    #[test]
    fn matches_launchpad_food_golden_vector() {
        let report = analyze_business_model(&model(6_500, 3_500, 200_000, 200, 500_000, 300_000, 400_000, CostCoverage::Partial {
            omitted_categories: vec!["owner labor".into(), "permit and municipal fees".into()],
        })).expect("valid food scenario");
        assert_eq!(report.monthly_scenario.revenue_minor, 1_300_000);
        assert_eq!(report.monthly_scenario.variable_costs_minor, 700_000);
        assert_eq!(report.monthly_scenario.contribution_minor, 600_000);
        assert_eq!(report.monthly_scenario.operating_result_before_excluded_items_minor, 400_000);
        assert_eq!(report.break_even, BreakEven::Reachable { units_per_month: 67 });
        assert_eq!(report.startup.funding_gap_minor, 400_000);
    }

    #[test]
    fn matches_launchpad_retail_golden_vector() {
        let report = analyze_business_model(&model(25_000, 16_000, 600_000, 80, 1_500_000, 2_500_000, 2_000_000, CostCoverage::Partial {
            omitted_categories: vec!["payment fees".into(), "returns and stock shrinkage".into(), "tax".into()],
        })).expect("valid retail scenario");
        assert_eq!(report.monthly_scenario.revenue_minor, 2_000_000);
        assert_eq!(report.monthly_scenario.variable_costs_minor, 1_280_000);
        assert_eq!(report.monthly_scenario.contribution_minor, 720_000);
        assert_eq!(report.monthly_scenario.operating_result_before_excluded_items_minor, 120_000);
        assert_eq!(report.break_even, BreakEven::Reachable { units_per_month: 67 });
        assert_eq!(report.startup.required_cash_minor, 4_000_000);
        assert_eq!(report.startup.funding_gap_minor, 2_000_000);
    }

    #[test]
    fn rounds_break_even_up() {
        let report = analyze_business_model(&model(10_000, 6_000, 100_001, 300, 0, 0, 0, complete())).unwrap();
        assert_eq!(report.break_even, BreakEven::Reachable { units_per_month: 26 });
    }

    #[test]
    fn zero_or_negative_contribution_is_unreachable() {
        let zero = analyze_business_model(&model(10_000, 10_000, 100_000, 300, 0, 0, 0, complete())).unwrap();
        let negative = analyze_business_model(&model(10_000, 12_000, 100_000, 300, 0, 0, 0, complete())).unwrap();
        assert_eq!(zero.break_even, BreakEven::Unreachable { reason: "unit_contribution_not_positive" });
        assert_eq!(negative.break_even, BreakEven::Unreachable { reason: "unit_contribution_not_positive" });
        assert_eq!(negative.unit_economics.contribution_per_unit_minor, -2_000);
    }

    #[test]
    fn zero_fixed_costs_has_zero_unit_break_even() {
        let report = analyze_business_model(&model(10_000, 6_000, 0, 10, 0, 0, 0, complete())).unwrap();
        assert_eq!(report.break_even, BreakEven::Reachable { units_per_month: 0 });
    }

    #[test]
    fn rejects_incomplete_cost_declaration_without_named_omissions() {
        let result = analyze_business_model(&model(10_000, 6_000, 100_000, 10, 0, 0, 0, CostCoverage::Partial {
            omitted_categories: vec![],
        }));
        assert_eq!(result.unwrap_err().code, "incomplete_costs_not_described");
    }

    #[test]
    fn rejects_blank_omitted_category() {
        let result = analyze_business_model(&model(10_000, 6_000, 100_000, 10, 0, 0, 0, CostCoverage::Partial {
            omitted_categories: vec!["  ".into()],
        }));
        assert_eq!(result.unwrap_err().code, "invalid_omitted_categories");
    }

    #[test]
    fn validates_currency_shape_but_does_not_claim_currency_admission() {
        assert_eq!(ScenarioCurrency::new("zar", 2).unwrap_err().code, "invalid_currency_code");
        assert_eq!(ScenarioCurrency::new("ZAR", 7).unwrap_err().code, "invalid_currency_precision");
        let valid = ScenarioCurrency::new("ZAR", 2).unwrap();
        assert_eq!(valid.code(), "ZAR");
        assert_eq!(valid.minor_unit_exponent(), 2);
    }

    #[test]
    fn rejects_input_outside_reference_safe_integer_range() {
        let result = analyze_business_model(&model(MAX_SAFE_INTEGER + 1, 0, 0, 1, 0, 0, 0, complete()));
        assert_eq!(result.unwrap_err().code, "invalid_amount");
    }

    #[test]
    fn rejects_calculated_overflow() {
        let result = analyze_business_model(&model(MAX_SAFE_INTEGER, 0, 0, 2, 0, 0, 0, complete()));
        assert_eq!(result.unwrap_err().code, "calculation_overflow");
    }

    #[test]
    fn rejects_startup_cash_overflow() {
        let result = analyze_business_model(&model(1, 0, 0, 1, MAX_SAFE_INTEGER, 1, 0, complete()));
        assert_eq!(result.unwrap_err().code, "calculation_overflow");
    }

    #[test]
    fn zero_result_funding_gap_and_conservation_invariants_hold_exhaustively() {
        for price in 0..=20 {
            for variable in 0..=20 {
                for fixed in 0..=25 {
                    for units in 0..=8 {
                        let report = analyze_business_model(&model(price, variable, fixed, units, 9, 7, 5, complete())).unwrap();
                        assert_eq!(i128::from(report.monthly_scenario.revenue_minor) - i128::from(report.monthly_scenario.variable_costs_minor), report.monthly_scenario.contribution_minor);
                        assert_eq!(report.monthly_scenario.contribution_minor - i128::from(report.monthly_scenario.fixed_costs_minor), report.monthly_scenario.operating_result_before_excluded_items_minor);
                        assert_eq!(report.startup.required_cash_minor, 16);
                        assert_eq!(report.startup.funding_gap_minor, 11);
                        if let BreakEven::Reachable { units_per_month } = report.break_even {
                            let contribution = report.unit_economics.contribution_per_unit_minor as u128;
                            assert!(u128::from(units_per_month) * contribution >= fixed as u128);
                            if units_per_month > 0 {
                                assert!((u128::from(units_per_month) - 1) * contribution < fixed as u128);
                            }
                        }
                    }
                }
            }
        }
    }
}
