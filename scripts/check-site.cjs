'use strict';

// Check the static entry points and their local dependencies without a build tool.
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const root = path.resolve(__dirname, '..');
const errors = [];
const checked = new Set();

function check(file) {
  if (checked.has(file)) return;
  checked.add(file);
  const absolute = path.resolve(root, file);
  if (!absolute.startsWith(root + path.sep)) {
    errors.push(`Reference outside site: ${file}`);
    return;
  }
  if (!fs.existsSync(absolute) || !fs.statSync(absolute).isFile()) {
    errors.push(`Missing file: ${file}`);
    return;
  }
  const extension = path.extname(file);
  if (!['.html', '.css', '.js'].includes(extension)) return;
  const source = fs.readFileSync(absolute, 'utf8');
  if (extension === '.js') {
    try { new vm.Script(source, { filename: file }); }
    catch (error) { errors.push(error.message); }
    return;
  }
  if (extension === '.html') {
    const structuredData = source.matchAll(/<script\b[^>]*\btype=["']application\/ld\+json["'][^>]*>([\s\S]*?)<\/script>/gi);
    for (const match of structuredData) {
      try { JSON.parse(match[1]); }
      catch (error) { errors.push(`Invalid structured data in ${file}: ${error.message}`); }
    }
  }
  const references = extension === '.html'
    ? [...source.matchAll(/\b(?:src|href)\s*=\s*["']([^"']+)["']/g)].map(match => match[1])
    : [...source.matchAll(/url\(\s*["']?([^\s"')]+)["']?\s*\)/g)].map(match => match[1]);
  for (const reference of references) {
    if (/^(?:[a-z][a-z\d+.-]*:|\/\/|#)/i.test(reference)) continue;
    const clean = decodeURIComponent(reference.split(/[?#]/)[0]);
    if (!clean) continue;
    check(clean.startsWith('/') ? clean.slice(1) : path.join(path.dirname(file), clean));
  }
}

for (const file of fs.readdirSync(root).filter(file => file.endsWith('.html'))) check(file);
check('js/models/YAM-LICENSE.txt');
if (errors.length) {
  console.error(errors.join('\n'));
  process.exitCode = 1;
} else {
  console.log(`Static site check passed: ${checked.size} pages and local dependencies.`);
}
