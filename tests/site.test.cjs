const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');

test('the homepage links directly to the EIG website', () => {
    const home = fs.readFileSync('index.html', 'utf8');
    assert.ok(home.includes('href="https://ufeig.com/"><span>Embodied Intelligence Group</span></a>'));
});
