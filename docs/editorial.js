'use strict';
const index=document.querySelector('.sidebar');
const toggle=document.querySelector('.index-toggle');
const links=[...document.querySelectorAll('.nav-links a')];
const sections=[...document.querySelectorAll('main section')];
function closeIndex(){index.classList.remove('is-open');toggle.setAttribute('aria-expanded','false');}
toggle.addEventListener('click',()=>{const open=index.classList.toggle('is-open');toggle.setAttribute('aria-expanded',String(open));});
index.querySelectorAll('a').forEach(a=>a.addEventListener('click',closeIndex));
document.addEventListener('keydown',e=>{if(e.key==='Escape')closeIndex();});
const normalize=s=>s.normalize('NFD').replace(/[\u0300-\u036f]/g,'').toLowerCase();
document.querySelector('#section-search').addEventListener('input',e=>{const term=normalize(e.target.value.trim());let count=0;links.forEach(a=>{a.hidden=!normalize(a.textContent).includes(term);if(!a.hidden)count++;});document.querySelector('#search-empty').hidden=count>0;});
let active=sections[0];
function updateActive(){active=sections[0];for(const section of sections){if(section.getBoundingClientRect().top<=window.innerHeight*.32)active=section;}links.forEach(a=>{const selected=a.hash==='#'+active.id;a.classList.toggle('active',selected);if(selected)a.setAttribute('aria-current','location');else a.removeAttribute('aria-current');});}
let scheduled=false;window.addEventListener('scroll',()=>{if(!scheduled){scheduled=true;requestAnimationFrame(()=>{updateActive();scheduled=false;});}},{passive:true});updateActive();
document.querySelector('#print-section').addEventListener('click',()=>{document.querySelectorAll('.print-target').forEach(s=>s.classList.remove('print-target'));active.classList.add('print-target');document.body.classList.add('print-section');window.print();});
window.addEventListener('afterprint',()=>{document.body.classList.remove('print-section');document.querySelectorAll('.print-target').forEach(s=>s.classList.remove('print-target'));});
