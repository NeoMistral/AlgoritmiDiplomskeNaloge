# Algoritmi diplomske naloge

To je repozitorij z implementacijami algoritmov, podatkovnimi objekti in testnimi primeri, uporabljenimi pri diplomski nalogi. Projekt je napisan v Rustu in vsebuje tudi enostaven grafični vmesnik za delo s problemi ter prikaz rezultatov.

## Struktura repozitorija

```text
.
|-- Cargo.toml
|-- src/
|   |-- algorithms/
|   |-- data_generation/
|   |-- objects/
|   |-- ruin_and_recreate/
|   |-- utils/
|   |-- app.rs
|   |-- main.rs
|   `-- tests.rs
`-- Tests/
    |-- Test10/
    |-- Test42/
    |-- Test200/
    `-- problem.png
```

## Algoritmi

Osnovni algoritmi so v mapi `src/algorithms/`. Datoteka `src/algorithms.rs` jih poveže v modul.

- `src/algorithms/greedy_vehicle.rs` vsebuje algoritem `Požrešna metoda po vozilih`.
- `src/algorithms/greedy_node.rs` vsebuje algoritem `Požrešna metoda po vozliščih`.
- `src/algorithms/greedy_vehicle_advanced.rs` vsebuje izboljšano različico algoritma `Nadgrajen požrešna metoda po vozilih`.
- `src/algorithms/node_corrections.rs` vsebuje algoritem `Metoda vozliščnih popravkov`.
- `src/algorithms/node_corrections_advanced.rs` vsebuje izboljšano različico algoritma `Nadgrajena metoda vozliščnih popravkov`.

Algoritem ruin-and-recreate je zaradi več korakov ločen v mapo `src/ruin_and_recreate/`:

- `src/ruin_and_recreate/ruin.rs` odstrani del trenutne rešitve.
- `src/ruin_and_recreate/recreate.rs` ponovno zgradi manjkajoči del rešitve.
- `src/ruin_and_recreate/ruin_and_recreate.rs` poveže oba koraka v iterativni algoritem `Uniči in ponovno ustvari`.

## Objekti in podatkovni model

Glavni podatkovni objekti so v mapi `src/objects/`. Datoteka `src/objects.rs` jih poveže v modul.

- `src/objects/problem.rs` definira `Problem` in `DistMat`. Tu je logika za nalaganje problema iz datotek z metodo `Problem::from_files` in shranjevanje z metodo `save_to_files`.
- `src/objects/solution.rs` definira `Solution` in `Route`. Tu so tudi metode za preverjanje veljavnosti rešitve, na primer `sanity_check`, ter izpis rešitve.

## Generiranje podatkov in benchmarki

Koda za pripravo testnih problemov in zagon primerjav je v mapi `src/data_generation/`.

- `src/data_generation/data_generation.rs` vsebuje generiranje naključnih problemov.
- `src/data_generation/benchmark_problem_generation.rs` vsebuje generiranje benchmark problemov.
- `src/data_generation/run_benchmarks.rs` vsebuje zagon benchmarkov nad pripravljenimi problemi.

## Pomožne funkcije

Pomožna koda je v mapi `src/utils/`.

- `src/utils/process_data.rs` vsebuje funkcije za obdelavo podatkov.
- `src/utils/plotting.rs` vsebuje funkcije za risanje oziroma vizualizacijo rezultatov.

## Testi in testni podatki

Datoteka `src/tests.rs` vsebuje Rust teste, ki zaženejo glavne algoritme na testnih problemih in za vsako rešitev pokličejo `sanity_check`.

Mapa `Tests/` vsebuje vhodne podatke in shranjene rezultate:

- `Tests/Test10/`, `Tests/Test42/` in `Tests/Test200/` vsebujejo testne probleme različnih velikosti.
- `locations.txt` vsebuje lokacije oziroma vozlišča problema.
- `vehicles.txt` vsebuje podatke o vozilih.
- `matrix.txt` vsebuje matriko razdalj.
- `*_solution.txt` vsebuje shranjene rešitve posameznih algoritmov.
- `all_stats.txt` vsebuje zbrane statistike.
- `coords.txt` je prisoten pri večjih testih, kjer so shranjene koordinate.
- `Tests/problem.png` je slika oziroma vizualizacija problema.


