import fs from "node:fs";
import process from "node:process";
import ELK from "elkjs";

function boxesOverlap(a, b) {
  return (
    a.x < b.x + b.width &&
    a.x + a.width > b.x &&
    a.y < b.y + b.height &&
    a.y + a.height > b.y
  );
}

function formatBox(node) {
  return `${node.id}[x=${node.x},y=${node.y},w=${node.width},h=${node.height}]`;
}

async function main() {
  const [, , graphPath, netlistPath] = process.argv;
  if (!graphPath || !netlistPath) {
    console.error(
      "Usage: node tests/elk_ci/verify_schematic_graph.mjs <schematic_graph.json> <netlist.json>"
    );
    process.exit(1);
  }

  const graphData = JSON.parse(fs.readFileSync(graphPath, "utf8"));
  const netlistData = JSON.parse(fs.readFileSync(netlistPath, "utf8"));

  const blocks = Array.isArray(graphData.blocks) ? graphData.blocks : [];
  const expectedNets = (Array.isArray(netlistData.nets) ? netlistData.nets : []).map(
    (net) => net.name
  );

  const elk = new ELK();
  const overlaps = [];
  const layoutErrors = [];
  const referencedNets = new Set();

  for (const block of blocks) {
    const nodes = Array.isArray(block.nodes) ? block.nodes : [];
    const edges = Array.isArray(block.edges) ? block.edges : [];
    const netLabels = Array.isArray(block.net_labels) ? block.net_labels : [];

    for (const edge of edges) {
      if (typeof edge.net === "string" && edge.net.length > 0) {
        referencedNets.add(edge.net);
      }
    }
    for (const label of netLabels) {
      if (typeof label.net === "string" && label.net.length > 0) {
        referencedNets.add(label.net);
      }
    }

    const blockGraph = {
      id: block.id,
      layoutOptions: {
        "elk.algorithm": "layered",
        "elk.edgeRouting": "ORTHOGONAL",
        "elk.spacing.nodeNode": "24",
      },
      children: nodes.map((node) => ({
        id: node.id,
        width: node.width,
        height: node.height,
        ports: (Array.isArray(node.ports) ? node.ports : []).map((port) => ({
          id: port.id,
        })),
      })),
      edges: edges.map((edge) => ({
        id: edge.id,
        sources: edge.sources,
        targets: edge.targets,
      })),
    };

    const laidOut = await elk.layout(blockGraph);
    const children = Array.isArray(laidOut.children) ? laidOut.children : [];

    for (const child of children) {
      if (
        !Number.isFinite(child.x) ||
        !Number.isFinite(child.y) ||
        !Number.isFinite(child.width) ||
        !Number.isFinite(child.height) ||
        child.width <= 0 ||
        child.height <= 0
      ) {
        layoutErrors.push(
          `Block ${block.id}: invalid bounding box for node ${formatBox(child)}`
        );
      }
    }

    for (let i = 0; i < children.length; i += 1) {
      for (let j = i + 1; j < children.length; j += 1) {
        const a = children[i];
        const b = children[j];
        if (boxesOverlap(a, b)) {
          overlaps.push(
            `Block ${block.id}: AABB overlap between ${formatBox(a)} and ${formatBox(b)}`
          );
        }
      }
    }
  }

  const missingNets = expectedNets.filter((name) => !referencedNets.has(name));

  if (layoutErrors.length > 0 || overlaps.length > 0 || missingNets.length > 0) {
    for (const err of layoutErrors) {
      console.error(`LAYOUT_ERROR: ${err}`);
    }
    for (const ov of overlaps) {
      console.error(`OVERLAP: ${ov}`);
    }
    if (missingNets.length > 0) {
      console.error(
        `DROPPED_NETS (${missingNets.length}): ${missingNets.join(", ")}`
      );
    }
    process.exit(1);
  }

  console.log(
    `OK: 0 overlaps, 0 dropped nets (${blocks.length} blocks, ${expectedNets.length} nets)`
  );
}

main().catch((err) => {
  console.error(err?.stack || String(err));
  process.exit(1);
});
