use std::fs;
use std::path::PathBuf;

use eframe::egui;
use rand::rngs::StdRng;
use rand::SeedableRng;

use crate::algorithms::greedy_node::greedy_node;
use crate::algorithms::greedy_vehicle::greedy_vehicle;
use crate::algorithms::greedy_vehicle_advanced::greedy_vehicle_advanced;
use crate::algorithms::node_corrections::node_corrections;
use crate::algorithms::node_corrections_advanced::node_corrections_advanced;
use crate::data_generation::data_generation::{
    BalanceMode, GeneratorConfig, SpatialMode, generate_random_problem,
};
use crate::objects::problem::Problem;
use crate::objects::solution::Solution;
use crate::ruin_and_recreate::ruin_and_recreate::ruin_and_recreate;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AlgorithmChoice {
    GreedyVehicle,
    GreedyVehicleAdvanced,
    GreedyNode,
    NodeCorrections,
    NodeCorrectionsAdvanced,
    RuinAndRecreate,
}

impl AlgorithmChoice {
    fn label(self) -> &'static str {
        match self {
            Self::GreedyVehicle => "greedy_vehicle",
            Self::GreedyVehicleAdvanced => "greedy_vehicle_advanced",
            Self::GreedyNode => "greedy_node",
            Self::NodeCorrections => "node_corrections",
            Self::NodeCorrectionsAdvanced => "node_corrections_advanced",
            Self::RuinAndRecreate => "ruin_and_recreate",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum UiSpatialMode {
    Linear,
    Clustered,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum UiBalanceMode {
    Balanced,
    ExcessSupply,
    ExcessDemand,
}

pub struct SolverApp {
    // Algorithm window state
    use_generated_problem: bool,
    locations_path: String,
    vehicles_path: String,
    matrix_path: String,
    selected_algorithm: AlgorithmChoice,
    node_correction_segment_len: i32,
    ruin_recreate_iterations: i32,
    export_solution_path: String,

    // Generator window state
    output_problem_dir: String,
    generator_seed: u64,
    spatial_mode: UiSpatialMode,
    num_clusters: usize,
    cluster_spread: f32,
    sign_by_cluster: bool,
    area_size: f32,
    num_locations: usize,
    positive_fraction: f32,
    quantity_min: i32,
    quantity_max: i32,
    balance_mode: UiBalanceMode,
    balance_ratio: f32,
    num_vehicles: usize,
    capacity_min: i32,
    capacity_max: i32,
    use_vehicle_range: bool,
    vehicle_range_min: f32,
    vehicle_range_max: f32,
    random_starts: bool,

    // Runtime state
    loaded_problem: Option<Problem>,
    generated_problem: Option<Problem>,
    last_solution: Option<Solution>,
    logs: String,
}

impl Default for SolverApp {
    fn default() -> Self {
        let cfg = GeneratorConfig::default();
        Self {
            use_generated_problem: false,
            locations_path: String::new(),
            vehicles_path: String::new(),
            matrix_path: String::new(),
            selected_algorithm: AlgorithmChoice::GreedyVehicle,
            node_correction_segment_len: 2,
            ruin_recreate_iterations: 100,
            export_solution_path: "solution_output.txt".to_owned(),
            output_problem_dir: "Tests/Generated".to_owned(),
            generator_seed: 42,
            spatial_mode: UiSpatialMode::Linear,
            num_clusters: 4,
            cluster_spread: 10.0,
            sign_by_cluster: true,
            area_size: cfg.area_size,
            num_locations: cfg.num_locations,
            positive_fraction: cfg.positive_fraction,
            quantity_min: cfg.quantity_range.0,
            quantity_max: cfg.quantity_range.1,
            balance_mode: UiBalanceMode::Balanced,
            balance_ratio: 2.0,
            num_vehicles: cfg.num_vehicles,
            capacity_min: cfg.capacity_range.0,
            capacity_max: cfg.capacity_range.1,
            use_vehicle_range: false,
            vehicle_range_min: 50.0,
            vehicle_range_max: 100.0,
            random_starts: cfg.random_starts,
            loaded_problem: None,
            generated_problem: None,
            last_solution: None,
            logs: "Solver UI ready.\n".to_owned(),
        }
    }
}

impl SolverApp {
    fn append_log(&mut self, line: impl Into<String>) {
        self.logs.push_str(&line.into());
        self.logs.push('\n');
    }

    fn pick_file(target: &mut String) {
        if let Some(path) = rfd::FileDialog::new().pick_file() {
            *target = path.to_string_lossy().to_string();
        }
    }

    fn pick_folder(target: &mut String) {
        if let Some(path) = rfd::FileDialog::new().pick_folder() {
            *target = path.to_string_lossy().to_string();
        }
    }

    fn current_generator_config(&self) -> GeneratorConfig {
        let spatial_mode = match self.spatial_mode {
            UiSpatialMode::Linear => SpatialMode::Linear,
            UiSpatialMode::Clustered => SpatialMode::Clustered {
                num_clusters: self.num_clusters.max(1),
                spread: self.cluster_spread.max(0.1),
                sign_by_cluster: self.sign_by_cluster,
            },
        };

        let balance_mode = match self.balance_mode {
            UiBalanceMode::Balanced => BalanceMode::Balanced,
            UiBalanceMode::ExcessSupply => BalanceMode::ExcessSupply {
                excess_ratio: self.balance_ratio.max(1.0),
            },
            UiBalanceMode::ExcessDemand => BalanceMode::ExcessDemand {
                excess_ratio: self.balance_ratio.max(1.0),
            },
        };

        let vehicle_range = if self.use_vehicle_range {
            Some((
                self.vehicle_range_min.min(self.vehicle_range_max),
                self.vehicle_range_min.max(self.vehicle_range_max),
            ))
        } else {
            None
        };

        GeneratorConfig {
            spatial_mode,
            area_size: self.area_size.max(1.0),
            num_locations: self.num_locations.max(2),
            positive_fraction: self.positive_fraction.clamp(0.01, 0.99),
            quantity_range: (
                self.quantity_min.min(self.quantity_max).max(1),
                self.quantity_min.max(self.quantity_max).max(1),
            ),
            balance_mode,
            num_vehicles: self.num_vehicles.max(1),
            capacity_range: (
                self.capacity_min.min(self.capacity_max).max(1),
                self.capacity_min.max(self.capacity_max).max(1),
            ),
            vehicle_range,
            random_starts: self.random_starts,
        }
    }

    fn generate_problem(&mut self) {
        self.append_log("Starting problem generation...");
        let cfg = self.current_generator_config();
        let mut rng = StdRng::seed_from_u64(self.generator_seed);

        match generate_random_problem(&cfg, &mut rng) {
            Ok(problem) => {
                self.append_log(format!(
                    "Generated problem with {} locations and {} vehicles.",
                    problem.num_locations(),
                    problem.num_vehicles()
                ));
                self.generated_problem = Some(problem);
            }
            Err(err) => {
                self.append_log(format!("Problem generation failed: {err}"));
            }
        }
    }

    fn save_generated_problem(&mut self) {
        let Some(problem) = self.generated_problem.as_ref() else {
            self.append_log("No generated problem available to save.");
            return;
        };

        let dir = PathBuf::from(self.output_problem_dir.trim());
        if dir.as_os_str().is_empty() {
            self.append_log("Output directory is empty.");
            return;
        }

        match problem.save_to_files(&dir) {
            Ok(()) => self.append_log(format!("Generated problem exported to {}", dir.display())),
            Err(err) => self.append_log(format!("Failed to export generated problem: {err}")),
        }
    }

    fn load_problem_from_files(&mut self) -> Result<(), String> {
        let l = self.locations_path.trim().to_owned();
        let v = self.vehicles_path.trim().to_owned();
        let m = self.matrix_path.trim().to_owned();

        if l.is_empty() || v.is_empty() || m.is_empty() {
            return Err("Please provide all three input paths.".to_owned());
        }

        self.append_log("Loading problem from files...");
        match Problem::from_files(&l, &v, &m) {
            Ok(problem) => {
                self.append_log(format!(
                    "Loaded problem: {} locations, {} vehicles.",
                    problem.num_locations(),
                    problem.num_vehicles()
                ));
                self.loaded_problem = Some(problem);
                Ok(())
            }
            Err(err) => Err(format!("Failed to load problem: {err}")),
        }
    }

    fn run_selected_algorithm(&mut self) {
        self.append_log("Starting optimization...");
        let selected_algorithm = self.selected_algorithm;
        let segment_len = self.node_correction_segment_len.max(1);
        let rr_iterations = self.ruin_recreate_iterations.max(1);

        let run_result = if self.use_generated_problem {
            if self.generated_problem.is_none() {
                self.append_log("Generated problem is not available, generating now.");
                self.generate_problem();
            }
            let Some(problem) = self.generated_problem.as_ref() else {
                return;
            };
            Self::run_algorithm_on_problem(problem, selected_algorithm, segment_len, rr_iterations)
        } else {
            if self.loaded_problem.is_none() && let Err(err) = self.load_problem_from_files() {
                self.append_log(err);
                return;
            }
            let Some(problem) = self.loaded_problem.as_ref() else {
                return;
            };
            Self::run_algorithm_on_problem(problem, selected_algorithm, segment_len, rr_iterations)
        };

        let (solution, sanity_result) = run_result;
        self.append_log(format!(
            "{} finished: {}",
            selected_algorithm.label(),
            solution
        ));
        self.append_log(format!("Solution details:\n{}", solution.display_verbose()));
        match sanity_result {
            Ok(()) => self.append_log("Sanity check passed."),
            Err(err) => self.append_log(format!("Sanity check failed: {err}")),
        }
        self.last_solution = Some(solution);
    }

    fn run_algorithm_on_problem(
        problem: &Problem,
        selected_algorithm: AlgorithmChoice,
        segment_len: i32,
        rr_iterations: i32,
    ) -> (Solution, Result<(), String>) {
        let mut solution = match selected_algorithm {
            AlgorithmChoice::GreedyVehicle => greedy_vehicle(problem),
            AlgorithmChoice::GreedyVehicleAdvanced => greedy_vehicle_advanced(problem),
            AlgorithmChoice::GreedyNode => greedy_node(problem),
            AlgorithmChoice::NodeCorrections => node_corrections(problem),
            AlgorithmChoice::NodeCorrectionsAdvanced => {
                node_corrections_advanced(problem)
            }
            AlgorithmChoice::RuinAndRecreate => ruin_and_recreate(problem, rr_iterations),
        };

        solution.calculate_stats();
        let sanity_result = solution.sanity_check(problem);
        (solution, sanity_result)
    }

    fn export_solution(&mut self) {
        let Some(solution) = self.last_solution.as_ref() else {
            self.append_log("No solution available for export.");
            return;
        };

        let path = self.export_solution_path.trim();
        if path.is_empty() {
            self.append_log("Export path is empty.");
            return;
        }

        match fs::write(path, format!("{}", solution.display_verbose())) {
            Ok(()) => self.append_log(format!("Solution exported to {path}")),
            Err(err) => self.append_log(format!("Failed to export solution: {err}")),
        }
    }
}

impl eframe::App for SolverApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        egui::Window::new("Algorithm Runner")
            .default_width(700.0)
            .show(ctx, |ui| {
                ui.heading("Problem source");
                ui.checkbox(
                    &mut self.use_generated_problem,
                    "Use generated problem (from generator window)",
                );
                ui.separator();

                ui.heading("Input files (when not using generated problem)");
                ui.horizontal(|ui| {
                    ui.label("locations.txt:");
                    ui.text_edit_singleline(&mut self.locations_path);
                    if ui.button("Browse").clicked() {
                        Self::pick_file(&mut self.locations_path);
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("vehicles.txt:");
                    ui.text_edit_singleline(&mut self.vehicles_path);
                    if ui.button("Browse").clicked() {
                        Self::pick_file(&mut self.vehicles_path);
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("matrix.txt:");
                    ui.text_edit_singleline(&mut self.matrix_path);
                    if ui.button("Browse").clicked() {
                        Self::pick_file(&mut self.matrix_path);
                    }
                });

                ui.separator();
                ui.heading("Algorithm");
                egui::ComboBox::from_label("Select algorithm")
                    .selected_text(self.selected_algorithm.label())
                    .show_ui(ui, |ui| {
                        ui.selectable_value(
                            &mut self.selected_algorithm,
                            AlgorithmChoice::GreedyVehicle,
                            AlgorithmChoice::GreedyVehicle.label(),
                        );
                        ui.selectable_value(
                            &mut self.selected_algorithm,
                            AlgorithmChoice::GreedyVehicleAdvanced,
                            AlgorithmChoice::GreedyVehicleAdvanced.label(),
                        );
                        ui.selectable_value(
                            &mut self.selected_algorithm,
                            AlgorithmChoice::GreedyNode,
                            AlgorithmChoice::GreedyNode.label(),
                        );
                        ui.selectable_value(
                            &mut self.selected_algorithm,
                            AlgorithmChoice::NodeCorrections,
                            AlgorithmChoice::NodeCorrections.label(),
                        );
                        ui.selectable_value(
                            &mut self.selected_algorithm,
                            AlgorithmChoice::NodeCorrectionsAdvanced,
                            AlgorithmChoice::NodeCorrectionsAdvanced.label(),
                        );
                        ui.selectable_value(
                            &mut self.selected_algorithm,
                            AlgorithmChoice::RuinAndRecreate,
                            AlgorithmChoice::RuinAndRecreate.label(),
                        );
                    });

                if self.selected_algorithm == AlgorithmChoice::NodeCorrectionsAdvanced {
                    ui.add(
                        egui::Slider::new(&mut self.node_correction_segment_len, 1..=20)
                            .text("segment_len"),
                    );
                }

                if self.selected_algorithm == AlgorithmChoice::RuinAndRecreate {
                    ui.add(
                        egui::Slider::new(&mut self.ruin_recreate_iterations, 1..=5000)
                            .text("iterations"),
                    );
                }

                ui.separator();
                ui.horizontal(|ui| {
                    if ui.button("Start").clicked() {
                        self.run_selected_algorithm();
                    }
                    if ui.button("Export").clicked() {
                        self.export_solution();
                    }
                });
                ui.horizontal(|ui| {
                    ui.label("Solution export path:");
                    ui.text_edit_singleline(&mut self.export_solution_path);
                    if ui.button("Browse").clicked()
                        && let Some(path) = rfd::FileDialog::new().save_file()
                    {
                        self.export_solution_path = path.to_string_lossy().to_string();
                    }
                });

                ui.separator();
                ui.heading("Logs / print output");
                egui::ScrollArea::vertical()
                    .max_height(260.0)
                    .show(ui, |ui| {
                        ui.add(
                            egui::TextEdit::multiline(&mut self.logs)
                                .desired_width(f32::INFINITY)
                                .desired_rows(14),
                        );
                    });
            });

        egui::Window::new("Problem Generator")
            .default_width(700.0)
            .show(ctx, |ui| {
                ui.heading("Generator parameters");
                ui.horizontal(|ui| {
                    ui.label("Seed:");
                    ui.add(egui::DragValue::new(&mut self.generator_seed));
                });
                ui.horizontal(|ui| {
                    ui.label("Spatial mode:");
                    ui.selectable_value(&mut self.spatial_mode, UiSpatialMode::Linear, "Linear");
                    ui.selectable_value(
                        &mut self.spatial_mode,
                        UiSpatialMode::Clustered,
                        "Clustered",
                    );
                });
                if self.spatial_mode == UiSpatialMode::Clustered {
                    ui.add(egui::Slider::new(&mut self.num_clusters, 1..=20).text("num_clusters"));
                    ui.add(
                        egui::Slider::new(&mut self.cluster_spread, 0.1..=100.0).text("spread"),
                    );
                    ui.checkbox(&mut self.sign_by_cluster, "sign_by_cluster");
                }

                ui.add(egui::Slider::new(&mut self.area_size, 1.0..=10000.0).text("area_size"));
                ui.add(egui::Slider::new(&mut self.num_locations, 2..=5000).text("num_locations"));
                ui.add(
                    egui::Slider::new(&mut self.positive_fraction, 0.01..=0.99)
                        .text("positive_fraction"),
                );

                ui.horizontal(|ui| {
                    ui.label("quantity range:");
                    ui.add(egui::DragValue::new(&mut self.quantity_min));
                    ui.add(egui::DragValue::new(&mut self.quantity_max));
                });

                ui.horizontal(|ui| {
                    ui.label("Balance mode:");
                    ui.selectable_value(&mut self.balance_mode, UiBalanceMode::Balanced, "Balanced");
                    ui.selectable_value(
                        &mut self.balance_mode,
                        UiBalanceMode::ExcessSupply,
                        "ExcessSupply",
                    );
                    ui.selectable_value(
                        &mut self.balance_mode,
                        UiBalanceMode::ExcessDemand,
                        "ExcessDemand",
                    );
                });
                if self.balance_mode != UiBalanceMode::Balanced {
                    ui.add(egui::Slider::new(&mut self.balance_ratio, 1.0..=10.0).text("ratio"));
                }

                ui.add(egui::Slider::new(&mut self.num_vehicles, 1..=200).text("num_vehicles"));
                ui.horizontal(|ui| {
                    ui.label("capacity range:");
                    ui.add(egui::DragValue::new(&mut self.capacity_min));
                    ui.add(egui::DragValue::new(&mut self.capacity_max));
                });

                ui.checkbox(&mut self.use_vehicle_range, "Use custom vehicle range");
                if self.use_vehicle_range {
                    ui.horizontal(|ui| {
                        ui.label("vehicle range:");
                        ui.add(egui::DragValue::new(&mut self.vehicle_range_min));
                        ui.add(egui::DragValue::new(&mut self.vehicle_range_max));
                    });
                }

                ui.checkbox(&mut self.random_starts, "Random starts");
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Output directory:");
                    ui.text_edit_singleline(&mut self.output_problem_dir);
                    if ui.button("Browse").clicked() {
                        Self::pick_folder(&mut self.output_problem_dir);
                    }
                });

                ui.horizontal(|ui| {
                    if ui.button("Generate problem").clicked() {
                        self.generate_problem();
                    }
                    if ui.button("Generate + Save").clicked() {
                        self.generate_problem();
                        self.save_generated_problem();
                    }
                });
            });
    }
}

pub fn run() -> Result<(), eframe::Error> {
    let options = eframe::NativeOptions::default();
    eframe::run_native(
        "Solver UI",
        options,
        Box::new(|_cc| Box::<SolverApp>::default()),
    )
}
