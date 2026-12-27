/** Build display-only index sets for camera motion or small devices.
 * Keep the original data and never use this path for dimensional checks.
 * Requires Node and meshoptimizer 0.25.0 at build time only.
 */
const fs = require('node:fs');
const path = require('node:path');
const crypto = require('node:crypto');
const {MeshoptSimplifier: opt} = require('meshoptimizer');
const zlib = require('node:zlib');
const source = process.argv[2], output = process.argv[3];
function requireThat(ok, reason) { if (!ok) throw Error(reason) }
function digest(x) { return crypto.createHash('sha256').update(x).digest('hex') }
function bytes(x) { return Buffer.from(x.buffer, x.byteOffset, x.byteLength) }
const model = JSON.parse(fs.readFileSync(path.join(source, 'manifest.json')));
const input = fs.readFileSync(path.join(source, 'robot.bin'));
requireThat(digest(input) === model.sha256, 'unrecognized assembly');
const raw = input.buffer, start = input.byteOffset, offset = model.offsets;
const xyz = new Float32Array(raw, start + offset.positions, model.vertexCount * 3);
const nrm = new Float32Array(raw, start + offset.normals, model.vertexCount * 3);
const index = new Uint32Array(raw, start + offset.indices, model.indexCount);
const poses = new Float32Array(raw, start + offset.matrices, model.frameCount * model.groupCount * 16);
const fallback = new Set(model.objects.flatMap(o=>o.frames?o.frames.flat():[]));
const table = [], parts = [], xyzList = [], nrmList = [], indicesList = [], drawList = [];
let num = 0, total = 0;

function decimate(m, id) {
    // Smooth faces may have different float normals at otherwise identical
    // positions. Collapse identical source positions for topology, then map
    // the reduced vertices back to sampled source normals on each corner.
    const {first, count, vertexFirst, vertexCount} = m;
    const target = Math.min(count, 3 * Math.max(32, Math.ceil(3 * Math.sqrt(count / 3))));
    const src = index.subarray(first, first + count);
    if (target === count || fallback.has(id)) return src;
    const vec = xyz.subarray(vertexFirst * 3, 3 * (vertexFirst + vertexCount));
    const weld = new Map(), pos = new Float32Array(vec.length);
    const remap = new Uint32Array(vertexCount), unique = [];
    const key = new Uint32Array(vec.buffer, vec.byteOffset, vec.length);
    for(let i=0; i<vertexCount; i++) {
        const k = key[i*3] + ',' + key[i*3+1] + ',' + key[i*3+2];
        let dest = weld.get(k);
        if(dest === undefined) {
            dest=weld.size; weld.set(k,dest);
            pos.set(vec.subarray(i*3,i*3+3),dest*3);
            unique.push([]);
        }
        remap[i]=dest;
        unique[dest].push(i+vertexFirst);
    }
    const ids = Uint32Array.from(src, i=>remap[i-vertexFirst]);
    const [reduced] = opt.simplify(ids, pos.subarray(0, weld.size*3), 3, target, 0.007);
    if (!reduced.length || reduced.length>=count) return src;
    const mapped = new Uint32Array(reduced.length);
    for(let j=0; j<reduced.length; j+=3) {
        const a=reduced[j]*3,b=reduced[j+1]*3,c=reduced[j+2]*3;
        const x=pos[b]-pos[a],y=pos[b+1]-pos[a+1],z=pos[b+2]-pos[a+2];
        const u=pos[c]-pos[a],v=pos[c+1]-pos[a+1],w=pos[c+2]-pos[a+2];
        const nx=y*w-z*v,ny=z*u-x*w,nz=x*v-y*u;
        for(let l=j;l<j+3;l++){
            let best=-Infinity, idx=-1;
            for(const i of unique[reduced[l]]) {
                const d=nx*nrm[3*i]+ny*nrm[3*i+1]+nz*nrm[3*i+2];
                if(d>best){best=d;idx=i}
            }
            requireThat(idx>=vertexFirst && idx<vertexFirst+vertexCount, 'bad lookup');
            mapped[l]=idx;
        }
    }
    return mapped;
}
async function run(){
    await opt.ready;
    fs.mkdirSync(output,{recursive:true});
    for(let id=0;id<model.meshes.length;id++){
        const m=model.meshes[id], display=decimate(m,id);
        requireThat(display.length>0 && display.length%3===0, 'missing object '+id);
        const unique=new Map(), normals=[], positions=[], compact=new Uint32Array(display.length);
        for(let i=0;i<display.length;i++){
            const vertex=display[i];
            if(!unique.has(vertex)){
                unique.set(vertex,unique.size);
                for(let j=vertex*3;j<vertex*3+3;j++){positions.push(xyz[j]);normals.push(nrm[j])}
            }
            compact[i]=num+unique.get(vertex);
        }
        xyzList.push(bytes(new Float32Array(positions)));
        nrmList.push(bytes(new Float32Array(normals)));
        indicesList.push(bytes(compact));
        drawList.push(bytes(display));
        table.push({...m,first:total,count:display.length,vertexFirst:num,vertexCount:unique.size});
        parts.push([total,display.length]);
        num+=unique.size;
        total+=display.length;
        if(id%250===0)console.log(id,num,total/3);
    }
    const preview=Buffer.concat([...xyzList,...nrmList,...indicesList,bytes(poses)]);
    const motion=Buffer.concat(drawList);
    const offsets={positions:0,normals:num*12,indices:num*24,matrices:num*24+total*4};
    const small={...model,offsets,sha256:digest(preview),byteLength:preview.length,indexCount:total,vertexCount:num,meshes:table,preview:true};
    const map={meshes:parts,source:model.sha256,sha256:digest(motion),indexCount:total};
    for (const [name,blob] of [['preview.bin',preview],['motion.bin',motion],
        ['preview.json',JSON.stringify(small)],['motion.json',JSON.stringify(map)]]) {
        fs.writeFileSync(path.join(output,name+'.gz'),zlib.gzipSync(blob,{level:7}));
    }
    console.log('Finished', JSON.stringify({vertices:num, faces:total/3, bytes:preview.length, fullFaces:model.indexCount/3}));
}
run().catch(e=>{console.error(e);process.exit(1)});
