// SPDX-License-Identifier: MIT
import assert from 'node:assert/strict';
import {execFileSync} from 'node:child_process';
import {createHash} from 'node:crypto';
import {copyFileSync, mkdtempSync, readFileSync, rmSync, writeFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join, resolve} from 'node:path';

assert.equal(process.argv.length, 6,
    'Usage: node brickwright/pack-bw12-ccd-release.mjs <bw.11-tarball> <scalar-module> <SIMD-module> <output-directory>');
const [baseArchive, scalarModule, simdModule, output] = process.argv.slice(2).map(path => resolve(path));
const hash = path => createHash('sha256').update(readFileSync(path)).digest('hex');
assert.equal(hash(baseArchive), 'df8525be00293bdfc7b86c6a0cf99113c503a3d0f7a77d1e0995400bf9207aaf', 'qualified bw.11 archive');
assert.equal(hash(scalarModule), 'fe01f40220d8ba3c0789fa2ab2a66d21908ba23c1c73c7a26f08fa32ffed9453', 'qualified scalar module');
assert.equal(hash(simdModule), 'b67ccd1093ff8a1e45510380980d6a8aea4a4668eceefe5cb36139ce72893ab1', 'qualified SIMD module');

const manifest = JSON.parse(readFileSync(new URL('../package.json', import.meta.url), 'utf8'));
assert.equal(manifest.version, '1.1.0-bw.12');
const stage = mkdtempSync(join(tmpdir(), 'jolt-bw12-pack-'));
try {
    execFileSync('tar', ['-xzf', baseArchive, '-C', stage]);
    const pkg = join(stage, 'package');
    const manifestPath = join(pkg, 'package.json');
    const base = JSON.parse(readFileSync(manifestPath, 'utf8'));
    assert.equal(base.version, '1.1.0-bw.11');
    assert.deepEqual(manifest, {...base, version: manifest.version});

    copyFileSync(scalarModule, join(pkg, manifest.exports['./wasm-compat'].default));
    copyFileSync(simdModule, join(pkg, manifest.exports['./wasm-simd-compat'].default));
    copyFileSync(new URL('../BRICKWRIGHT.md', import.meta.url), join(pkg, 'BRICKWRIGHT.md'));
    writeFileSync(manifestPath, JSON.stringify(manifest, null, 2) + '\n');
    process.stdout.write(execFileSync('npm', [
        'pack', '--ignore-scripts', '--json', '--pack-destination', output, pkg,
    ], {encoding: 'utf8'}));
} finally {
    rmSync(stage, {recursive: true, force: true});
}
