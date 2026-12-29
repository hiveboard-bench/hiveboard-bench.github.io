
const presentationSite = document.getElementById('presentation-site');
const appContainer = document.getElementById('app');
const openViewerBtn = document.getElementById('open-viewer-btn');
const backToPresentationBtn = document.getElementById('back-to-presentation-btn');

let viewerPromise = null;
let returnTo = 0; // where the page was when the 3D builder opened

function loadViewer() {
    if (!viewerPromise) viewerPromise = import('./viewer.js');
    return viewerPromise;
}

async function openViewer() {
    if (!presentationSite || !appContainer) return;

    openViewerBtn?.classList.add('is-viewer-loading');
    try {
        await loadViewer();
    } catch (err) {
        console.error('Failed to load the 3D viewer', err);
        return;
    } finally {
        openViewerBtn?.classList.remove('is-viewer-loading');
    }

    const resetBtn = document.getElementById('reset-scene');
    if (resetBtn) resetBtn.click();

    returnTo = window.scrollY;
    presentationSite.style.display = 'none';
    appContainer.classList.remove('hidden-app');
    window.dispatchEvent(new Event('resize'));
}

window.hiveboardOpenViewer = openViewer;

if (openViewerBtn) {
    openViewerBtn.addEventListener('click', openViewer);

    const prefetch = () => loadViewer();
    openViewerBtn.addEventListener('pointerenter', prefetch, { once: true });
    openViewerBtn.addEventListener('focusin', prefetch, { once: true });
}

if (backToPresentationBtn && presentationSite && appContainer) {
    backToPresentationBtn.addEventListener('click', () => {
        appContainer.classList.add('hidden-app');
        presentationSite.style.display = 'block';
        window.scrollTo({ top: returnTo, behavior: 'instant' });
    });
}

const simFrame = document.getElementById('sim-frame');
if (simFrame && 'IntersectionObserver' in window) {
    let simVisible = true;

    const tellSim = () => simFrame.contentWindow?.postMessage(
        { type: 'hiveboard-sim-visibility', visible: simVisible }, '*');

    new IntersectionObserver(([entry]) => {
        simVisible = entry.isIntersecting;
        tellSim();
    }, { rootMargin: '100px' }).observe(simFrame);

    window.addEventListener('message', (event) => {
        if (event.source === simFrame.contentWindow && event.data?.type === 'hiveboard-sim-ready') {
            tellSim();
        }
    });
}

// Section menu: marks the section being read, and keeps it in view on the mobile bar
const sectionNav = document.querySelector('.sidebar-nav');
if (sectionNav && presentationSite) {
    const entries = [...sectionNav.querySelectorAll('a[href^="#"]')]
        .map((link) => ({ link, section: document.getElementById(link.hash.slice(1)) }))
        .filter((entry) => entry.section);
    const reducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)');
    let current = null;
    let queued = false;

    const centerInBar = (link) => {
        if (sectionNav.scrollWidth <= sectionNav.clientWidth) return;
        sectionNav.scrollTo({
            left: link.offsetLeft - (sectionNav.clientWidth - link.offsetWidth) / 2,
            behavior: reducedMotion.matches ? 'auto' : 'smooth'
        });
    };

    const update = () => {
        queued = false;
        if (!presentationSite.offsetHeight) return; // the 3D builder is open

        const line = window.innerHeight * 0.35;
        const page = document.documentElement;
        const atEnd = window.scrollY > 0 && window.scrollY + window.innerHeight >= page.scrollHeight - 2;
        let next = entries[0];
        for (const entry of entries) {
            if (entry.section.getBoundingClientRect().top <= line) next = entry;
        }
        if (atEnd) next = entries[entries.length - 1];
        if (next === current) return;

        current?.link.classList.remove('active');
        current?.link.removeAttribute('aria-current');
        current = next;
        current.link.classList.add('active');
        current.link.setAttribute('aria-current', 'true');
        centerInBar(current.link);
    };

    const queueUpdate = () => {
        if (queued) return;
        queued = true;
        requestAnimationFrame(update);
    };

    window.addEventListener('scroll', queueUpdate, { passive: true });
    window.addEventListener('resize', () => {
        queueUpdate();
        if (current) centerInBar(current.link);
    });
    // Images and panels change section positions after load
    if ('ResizeObserver' in window) new ResizeObserver(queueUpdate).observe(presentationSite);
    queueUpdate();
}
