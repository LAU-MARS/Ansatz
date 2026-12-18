//! Read the local lab's float64 triangle records and a JSON array of unit axes.
use ansatz_planner::sweep::{blockers, entry_blockers, segment_blockers, Mesh};
use std::{env, fs, io};

fn read_mesh(bytes: &mut &[u8]) -> Result<Mesh, &'static str> {
    fn num(b: &mut &[u8]) -> Result<u32, &'static str> {
        let chunk = b.get(..4).ok_or("Truncated mesh")?;
        let n = u32::from_le_bytes(chunk.try_into().unwrap());
        *b = &b[4..];
        Ok(n)
    }
    let id = num(bytes)?;
    let nv = num(bytes)? as usize;
    let ni = num(bytes)? as usize;
    if nv > bytes.len() / 24 || ni > bytes.len() / 4 || ni % 3 != 0 {
        return Err("Invalid mesh counts");
    }
    let mut vertices = Vec::with_capacity(nv);
    for _ in 0..nv {
        let mut point = [0.; 3];
        for value in &mut point {
            let chunk = bytes.get(..8).ok_or("Truncated vertex")?;
            *value = f64::from_le_bytes(chunk.try_into().unwrap());
            *bytes = &bytes[8..];
        }
        vertices.push(point);
    }
    let mut triangles = Vec::with_capacity(ni / 3);
    for _ in 0..ni / 3 {
        triangles.push([num(bytes)?, num(bytes)?, num(bytes)?]);
    }
    Ok(Mesh {
        id,
        vertices,
        triangles,
    })
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let data = fs::read(env::args().nth(1).ok_or("Expected mesh file")?)?;
    let mut bytes = data.as_slice();
    let mut meshes = Vec::new();
    while !bytes.is_empty() {
        meshes.push(read_mesh(&mut bytes)?);
    }
    let axes: Vec<[f64; 3]> = serde_json::from_reader(io::stdin())?;
    let test = match env::args().nth(2).as_deref() {
        None => blockers,
        Some("entry") => entry_blockers,
        Some("segment") => segment_blockers,
        Some(_) => return Err("Expected entry, segment or no mode".into()),
    };
    let mut result = Vec::new();
    for axis in axes {
        result.push(test(&meshes, axis, 1e-7).map_err(|e| format!("{e:?}"))?);
    }
    serde_json::to_writer(io::stdout(), &result)?;
    Ok(())
}
