# **QBtoWEIS**

**QBtoWEIS** is an extension of the WEIS (Wind Energy with Integrated Servo-control) framework that integrates the capabilities of QBlade to expand the design and optimization process for floating offshore wind turbines. By adding computationally highly optimized methods for wake aerodynamics and structural modeling, QBtoWEIS creates an even more versatile and powerful multi-fidelity toolchain, offering greater flexibility in co-design and optimization.

---

## **WEIS**

[WEIS](https://github.com/WISDEM/WEIS) is a comprehensive framework developed by the National Renewable Energy Laboratory (NREL) that integrates several NREL-developed tools for the design optimization of floating offshore wind turbines. It facilitates aero-servo-hydro-elastic modeling, structural analysis, and control system design, enabling a holistic approach to floating wind turbine development.

---

## **QBlade**

[QBlade](https://qblade.org/) is a versatile aero-servo-hydro-elastic simulation tool for wind turbines. It features a highly optimized lifting-line free vortex wake algorithm, which ensures efficient and accurate wake modeling. The underlying structural model implemented in QBlade supports Euler-Bernoulli, Timoshenko and Timoshenko FPM theory, all of which provide computationally efficient structural models. Notably, all three approaches can be associated with similar computational costs, allowing for flexibility in model selection without sacrificing performance.

[QBlade Documentation →](https://docs.qblade.org/)

---

## **Additional Packages**

QBtoWEIS integrates additional open-source packages to extend WEIS capabilities:

* [**QBlade**](https://qblade.org/) — wind turbine aeroelastic simulation tool
* [**SONATA**](https://github.com/ptrbortolotti/SONATA) — toolbox for multidisciplinary rotor blade design, structural optimization, and aeroelastic analysis

---

## **Installation**

The setup process is fully automated once you’ve cloned the repository.

1. Add the `conda-forge` channel:

   ```bash
   conda config --add channels conda-forge
   ```

2. Clone the repository:

   ```bash
   git clone https://github.com/rbehrensdeluna/QBtoWEIS.git
   ```

---

### **About Conda**

QBtoWEIS uses [Conda](https://github.com/conda-forge/miniforge) to manage dependencies and environments cleanly.
We recommend installing the **Miniforge3** distribution — it’s lightweight, cross-platform, and uses the community-maintained **conda-forge** channel by default.

If you already have **Anaconda** or **Miniconda**, you can still use them — just ensure Conda is initialized in your terminal (e.g., run `conda init bash` once).

> *Tip:* Using [`mamba`](https://github.com/mamba-org/mamba) instead of `conda` can significantly speed up environment creation.
> Once Miniforge is installed, you can enable it with:
>
> ```bash
> conda install -n base -c conda-forge mamba
> ```
>
> Then simply replace `conda` with `mamba` in the commands or installer script.

---

### **Quick Install (Recommended)**

If you want to get started quickly, use the provided installer script for your operating system, located in the installation directory.
This will automatically set up the environment and dependencies.

#### **Windows**

Download or clone this repository, then double-click:

```
Install-QBtoWEIS.bat
```

> Or run it from the command line:
>
> ```cmd
> Install-QBtoWEIS.bat
> ```

#### **Linux / macOS / WSL2**

Download or clone this repository, then run the shell installer:

```bash
chmod +x install_qbtoweis.sh
./install_qbtoweis.sh
```

---

### **Manual Installation (Alternative)**

If you prefer to install everything manually, follow these steps:

```bash
conda config --add channels conda-forge
git clone https://github.com/rbehrensdeluna/QBtoWEIS.git
cd QBtoWEIS
conda env create --name qbweis-env -f environment.yml
conda activate qbweis-env
conda install -y petsc4py mpi4py pyoptsparse   # (Mac/Linux only; Windows users may need manual mpi4py install)
pip install -e .
```

When running QBtoWEIS in the future, activate the environment:

```bash
conda activate qbweis-env
```

---

### **Download QBlade After Installation**

1. Download **QBladeCE or QBladeEE v2.1.0 (other versions are not supported)**
   → [https://qblade.org/downloads/](https://qblade.org/downloads/)

   Place it anywhere you like — we recommend using the same directory as your `QBtoWEIS` repository.

2. *(Optional but recommended)* Configure the QBlade DLL path:
   Open the following file in an editor:

   ```
   <directory>/QBtoWEIS/weis/inputs/modeling_schema.yaml
   ```

   Locate the `path2qb_dll` entry and update it from:

   ```yaml
   default: None
   ```

   to the full path of your **QBlade** DLL or shared object, for example:

   ```yaml
   default: C:\Users\JohnDoe\QBtoWEIS\QBladeCE_2.1.0\QBladeCE_2.1.0.dll # Windows
   default: /home/johndoe/QBladeEE_2.1.0/libQBladeEE_2.1.0.so.1.0.0 # Unix
   ```

3. Save the file.

4. Test your setup with an example case:

   ```bash
   conda activate qbweis-env
   cd QBtoWEIS/qb_examples/00_run_test
   python weis_driver_oc3.py
   ```

---

### **Optional: Coupling with SONATA (Linux / macOS / WSL2 only)**

[SONATA](https://github.com/ptrbortolotti/SONATA) computes the fully populated 6x6 stiffness and mass matrices of the blade cross sections, using [ANBA4](https://github.com/ANBA4/anba4) as the cross-sectional solver. QBtoWEIS passes these matrices to QBlade. SONATA is only needed if you set `SONATA: flag: True` in the modeling options.

Install QBtoWEIS first, then add SONATA to the same environment:

1. Install the additional dependencies:

   ```bash
   conda activate qbweis-env
   conda install -c conda-forge python=3.12 fenics=2019.1.0 mshr pythonocc-core=7.8.1.1 pint intervaltree palettable pyyaml
   pip install shapely triangle
   ```

   If this changes the Python version of the environment, run `pip install -e .` in the `QBtoWEIS` directory again.

2. Install ANBA4 and SONATA next to the `QBtoWEIS` directory. Please use the commits given here: newer SONATA versions expect windIO 2 input and are not compatible with the coupling yet.

   ```bash
   cd <directory>            # the directory that contains QBtoWEIS
   git clone https://github.com/ANBA4/anba4.git
   cd anba4
   git checkout 85f673f
   pip install -e .
   cd ..

   git clone https://github.com/ptrbortolotti/SONATA.git
   cd SONATA
   git checkout 9f037d7
   pip install -e .
   ```

3. Allow SONATA to receive the blade directly from QBtoWEIS. In `SONATA/SONATA/classBlade.py`, find `__init__()` of the `Blade` class and add this branch directly after the `if 'filename' in kwargs:` block:

   ```python
        elif 'weis_dict' in kwargs:
            yml = kwargs.get('weis_dict')
            self.yml = yml

            airfoils = [Airfoil(af) for af in yml.get('airfoils')]
            self.materials = read_materials(yml.get('materials'))

            self.read_yaml(yml.get('components').get('blade'), airfoils, **kwargs)
   ```

4. Check the installation. This command must finish without an error:

   ```bash
   python -c "from weis.gebt.sonata_wrapper import SONATA_WEIS"
   ```

5. Run an example :

   ```bash
   cd <directory>/QBtoWEIS/qb_examples/06_sonata
   python weis_driver_iea15mw.py
   ```

To use SONATA in your own study, add the following to the modeling options:

```yaml
QBlade:
    Blade:
        BEAMTYPE: 2             # Timoshenko beam with fully populated matrices

SONATA:
    flag: True
    radial_stations: [0., 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.]
    mesh_resolution: 400        # number of points along the cross section profile
```

The cross sections are written to `QBtoWEIS/sonata_temp/<QB_run_mod>_BeamDyn_Blade.dat`, from where QBtoWEIS reads them to set up the QBlade blade model. All SONATA options are listed in `weis/inputs/modeling_schema.yaml`.

> *Note:* Updating an existing environment with the installer script (`conda env update --prune`) can remove the SONATA dependencies. In that case, repeat step 1.

---

### **Troubleshooting**

If you experience issues creating the Conda environment (especially under WSL2), try increasing your memory allocation:
🔗 [Microsoft Docs: Increase Memory and CPU Limits for WSL2](https://learn.microsoft.com/en-us/answers/questions/1296124/how-to-increase-memory-and-cpu-limits-for-wsl2-win)



