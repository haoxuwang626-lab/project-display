"""Execute the notebook in the project directory and save fresh outputs."""

import sys
from pathlib import Path

import nbformat
from jupyter_client import KernelManager
from nbclient import NotebookClient


def main():
    root = Path(__file__).resolve().parent
    notebook_path = root / "hackathon.ipynb"
    notebook = nbformat.read(notebook_path, as_version=4)
    kernel = KernelManager(kernel_name="python3")
    kernel.kernel_spec.argv = [sys.executable, "-m", "ipykernel_launcher", "-f", "{connection_file}"]

    def report_cell(cell, cell_index):
        if cell.cell_type == "code":
            print(f"Running cell {cell_index + 1}/{len(notebook.cells)}", flush=True)

    def report_output(cell, cell_index, execute_reply):
        for output in cell.outputs:
            if output.output_type == "stream":
                print(output.text, end="", flush=True)

    client = NotebookClient(
        notebook,
        km=kernel,
        timeout=180,
        resources={"metadata": {"path": str(root)}},
        on_cell_start=report_cell,
        on_cell_executed=report_output,
    )
    client.execute(cleanup_kc=True)
    output_path = notebook_path.with_suffix(".ipynb.tmp")
    nbformat.write(notebook, output_path)
    output_path.replace(notebook_path)
    print(f"Saved {notebook_path}")


if __name__ == "__main__":
    main()
